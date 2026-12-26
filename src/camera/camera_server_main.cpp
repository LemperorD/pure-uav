// 唯一相机采集进程：AR0234 全局快门 UVC 双目 + 帧内嵌 IMU 采集，只在这里初始化设备。
// main 内的 VIO（或独立 vio_live / vio_bench）与 detect_rt 从两条共享内存通道取帧。
#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "camera_shm.hpp"
#include "cpu_affinity.hpp"
#include "frame_publisher.hpp"
#include "uvc_camera.hpp"

namespace {
using pure_uav::UvcCamera;
using pure_uav::camera::FramePublisher;
using pure_uav::camera::PublisherConfig;
using pure_uav::camera::StreamMeta;

volatile std::sig_atomic_t interrupted = 0;
void onSignal(int /*unused*/) {
    interrupted = 1;
}

struct ServerConfig {
    std::string backend = "uvc";
    UvcCamera::Config uvc;
    PublisherConfig publisher;
    double status_period_s = 1.0;
    int ready_timeout_ms = 5000;
};

void usage(const char* name) {
    std::fprintf(stderr,
                 "用法: %s [选项]\n"
                 "  相机服务：独占 AR0234 UVC 双目采集，向 VIO / 检测分发共享内存帧。\n"
                 "  --config FILE       配置文件（默认 config/camera.yaml）\n"
                 "  --check-config      只校验配置，不打开相机/不创建通道\n"
                 "  --vio-channel NAME  VIO 通道名（覆盖配置）\n"
                 "  --color-channel NAME 彩色通道名（覆盖配置）\n"
                 "  --color-max-hz N    彩色通道限频（覆盖配置）\n"
                 "  -h, --help          帮助\n",
                 name);
}

template <typename T>
void read(const YAML::Node& node, const char* key, T& out) {
    if (node && node[key]) {
        out = node[key].as<T>();
    }
}

template <typename T>
void readOptional(const YAML::Node& node, const char* key, std::optional<T>& out) {
    if (node && node[key]) {
        out = node[key].as<T>();
    }
}

void readRect(const YAML::Node& node, const char* key, cv::Rect& out) {
    if (!node || !node[key]) {
        return;
    }
    const auto values = node[key].as<std::vector<int>>();
    if (values.size() != 4U) {
        throw std::runtime_error(std::string("camera.") + key + " must be [x, y, width, height]");
    }
    out = cv::Rect(values[0], values[1], values[2], values[3]);
}

std::string locateConfig(const std::string& path) {
    if (std::filesystem::exists(path)) {
        return path;
    }
    std::error_code ec;
    auto base = std::filesystem::read_symlink("/proc/self/exe", ec);
    if (ec) {
        return path;
    }
    for (int level = 0; level < 6 && base.has_parent_path(); ++level) {
        base = base.parent_path();
        const auto candidate = base / path;
        if (std::filesystem::exists(candidate)) {
            return candidate.string();
        }
    }
    return path;
}

bool loadConfig(const YAML::Node& root, ServerConfig& out, std::string& error) {
    try {
        const YAML::Node cam = root["camera"];
        if (!cam || !cam.IsMap()) {
            error = "config/camera.yaml: missing 'camera' section";
            return false;
        }
        read(cam, "backend", out.backend);
        if (out.backend != "uvc") {
            error = "config/camera.yaml: camera.backend must be 'uvc' (AR0234); Orbbec/RealSense backends have been removed";
            return false;
        }

        read(cam, "width", out.uvc.width);
        read(cam, "height", out.uvc.height);
        read(cam, "fps", out.uvc.fps);
        read(cam, "warmup_frames", out.uvc.warmup_frames);
        read(cam, "device", out.uvc.device);

        bool use_depth = false;
        read(cam, "use_depth", use_depth);
        if (use_depth) {
            error = "config/camera.yaml: UVC backend requires use_depth: false";
            return false;
        }

        std::string range_calib;
        read(cam, "range_color_calibration_path", range_calib);
        if (!range_calib.empty()) {
            error = "config/camera.yaml: UVC backend does not accept range_color_calibration_path";
            return false;
        }

        std::string pixel_format = "mjpg";
        read(cam, "pixel_format", pixel_format);
        if (!pure_uav::parseUvcPixelFormat(pixel_format, &out.uvc.pixel_format)) {
            error = "config/camera.yaml: camera.pixel_format must be MJPG or YUYV";
            return false;
        }

        std::string view = "stereo";
        read(cam, "output", view);
        if (!pure_uav::parseUvcView(view, &out.uvc.view)) {
            error = "config/camera.yaml: camera.output must be left, right, stitched or stereo";
            return false;
        }

        read(cam, "embedded_imu", out.uvc.embedded_imu);
        read(cam, "strip_width", out.uvc.strip_width);
        readRect(cam, "left_crop", out.uvc.left_rect);
        readRect(cam, "right_crop", out.uvc.right_rect);
        read(cam, "decode_scale", out.uvc.decode_scale);
        int view_w = 0;
        int view_h = 0;
        read(cam, "view_width", view_w);
        read(cam, "view_height", view_h);
        if (out.uvc.decode_scale == 1 && view_w > 0 && view_h > 0 && view_w * 2 == out.uvc.outputWidth() && view_h * 2 == out.uvc.outputHeight()) {
            out.uvc.decode_scale = 2;
        }
        readOptional(cam, "auto_exposure", out.uvc.auto_exposure);
        readOptional(cam, "exposure", out.uvc.exposure);
        readOptional(cam, "gain", out.uvc.gain);
        readOptional(cam, "white_balance", out.uvc.white_balance);
        readOptional(cam, "auto_white_balance", out.uvc.auto_white_balance);
        readOptional(cam, "brightness", out.uvc.brightness);
        readOptional(cam, "contrast", out.uvc.contrast);
        readOptional(cam, "sharpness", out.uvc.sharpness);
        readOptional(cam, "backlight_compensation", out.uvc.backlight_compensation);
        readOptional(cam, "power_line_frequency", out.uvc.power_line_frequency);

        if (!UvcCamera::validateConfig(out.uvc, &error)) {
            return false;
        }

        const YAML::Node channels = root["channels"];
        read(channels, "vio_name", out.publisher.vio_name);
        read(channels, "color_name", out.publisher.color_name);
        read(channels, "slots", out.publisher.slots);
        int vio_bytes = 0;
        int color_bytes = 0;
        read(channels, "vio_slot_bytes", vio_bytes);
        read(channels, "color_slot_bytes", color_bytes);
        if (vio_bytes > 0) {
            out.publisher.vio_payload_bytes = static_cast<size_t>(vio_bytes);
        }
        if (color_bytes > 0) {
            out.publisher.color_payload_bytes = static_cast<size_t>(color_bytes);
        }
        read(channels, "color_max_hz", out.publisher.color_max_hz);
        read(channels, "ready_timeout_ms", out.ready_timeout_ms);

        // UVC 只在彩色通道真正需要的那一帧解码 BGR（VIO 每帧只解灰度）。
        out.uvc.color_hz = out.publisher.color_max_hz;

        const YAML::Node runtime = root["runtime"];
        read(runtime, "status_period_s", out.status_period_s);

        if (out.uvc.width < 320 || out.uvc.width > 4096 || out.uvc.height < 240 || out.uvc.height > 2160 || out.uvc.fps < 1 || out.uvc.fps > 120) {
            error = "config/camera.yaml: camera resolution/fps out of range";
            return false;
        }
        if (out.publisher.vio_name.empty() || out.publisher.vio_name.front() != '/' || out.publisher.color_name.empty() || out.publisher.color_name.front() != '/' || out.publisher.vio_name == out.publisher.color_name) {
            error = "config/camera.yaml: channel names must be distinct and start with '/'";
            return false;
        }
        if (out.publisher.slots < 2 || out.publisher.color_max_hz < 0 || out.publisher.color_max_hz > 60 || out.publisher.vio_payload_bytes < 1024U * 1024U || out.publisher.color_payload_bytes < 64U * 1024U) {
            error = "config/camera.yaml: invalid slots / color_max_hz / slot bytes";
            return false;
        }

        const size_t output_pixels = static_cast<size_t>(out.uvc.outputWidth()) * static_cast<size_t>(out.uvc.outputHeight());
        const size_t vio_needed = output_pixels * (out.uvc.view == pure_uav::UvcView::stereo ? 2U : 1U) + (out.uvc.embedded_imu ? 11U * sizeof(pure_uav::camera::ShmImuSample) : 0U);
        const bool encoded_stitched = out.uvc.view == pure_uav::UvcView::stitched && out.uvc.pixel_format == pure_uav::ColorEncoding::jpeg;
        if (vio_needed > out.publisher.vio_payload_bytes || (out.publisher.color_max_hz > 0 && !encoded_stitched && output_pixels * 3U > out.publisher.color_payload_bytes)) {
            error = "config/camera.yaml: UVC output exceeds configured shared-memory slots";
            return false;
        }
        if (out.status_period_s < 0.1 || out.status_period_s > 60.0) {
            error = "config/camera.yaml: status_period_s out of range";
            return false;
        }
        error.clear();
        return true;
    } catch (const std::exception& e) {
        error = std::string("config/camera.yaml: ") + e.what();
        return false;
    }
}

StreamMeta buildUvcStreamMeta(const ServerConfig& cfg) {
    StreamMeta meta;
    meta.width = static_cast<uint32_t>(cfg.uvc.outputWidth());
    meta.height = static_cast<uint32_t>(cfg.uvc.outputHeight());
    meta.fps = static_cast<uint32_t>(cfg.uvc.fps);
    meta.has_stereo = cfg.uvc.view == pure_uav::UvcView::stereo ? 1U : 0U;
    meta.has_imu = cfg.uvc.embedded_imu ? 1U : 0U;
    const bool encoded_stitched = cfg.uvc.view == pure_uav::UvcView::stitched && cfg.uvc.pixel_format == pure_uav::ColorEncoding::jpeg;
    meta.color_encoding = static_cast<uint32_t>(encoded_stitched ? pure_uav::ColorEncoding::jpeg : pure_uav::ColorEncoding::bgr);
    return meta;
}

int runCameraService(UvcCamera& camera, const ServerConfig& cfg, FramePublisher& publisher, int ready_fd) {
    std::string error;
    if (!camera.startWithFrames(cfg.uvc, [&publisher](const pure_uav::CameraFrames& frames) { publisher.publish(frames); }, &error)) {
        std::fprintf(stderr, "[camera_server] 相机启动失败（设备可能被其他进程占用或未连接）: %s\n", error.c_str());
        publisher.stop();
        return 1;
    }

    const StreamMeta meta = buildUvcStreamMeta(cfg);
    publisher.activate(meta);
    std::fprintf(stderr, "[camera_server] 已就绪: backend=uvc %ux%u@%u stereo=%u imu=%u，两通道可连接\n", meta.width, meta.height, meta.fps, meta.has_stereo, meta.has_imu);

    int exit_code = 0;
    if (ready_fd >= 0) {
        const char marker = 'R';
        ssize_t written;
        do {
            written = write(ready_fd, &marker, sizeof(marker));
        } while (written < 0 && errno == EINTR);
        close(ready_fd);
        if (written != static_cast<ssize_t>(sizeof(marker))) {
            std::fprintf(stderr, "[camera_server] 无法通知宿主进程相机就绪\n");
            interrupted = 1;
            exit_code = 1;
        }
    }

    const auto period = std::chrono::milliseconds(static_cast<int>(cfg.status_period_s * 1000.0));
    auto last_status = std::chrono::steady_clock::now() - period;
    while (interrupted == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (!camera.running()) {
            std::fprintf(stderr, "[camera_server] 采集线程已退出，停止服务（由外部托管方负责重启）\n");
            exit_code = 1;
            break;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now - last_status >= period) {
            last_status = now;
            const auto stats = publisher.stats();
            std::fprintf(stderr, "[camera_server] vio=%llu imu=%llu color=%llu limited=%llu dropped=%llu shm_dropped=%llu\n", static_cast<unsigned long long>(stats.vio_frames),
                         static_cast<unsigned long long>(stats.imu_frames), static_cast<unsigned long long>(stats.color_frames), static_cast<unsigned long long>(stats.color_rate_limited),
                         static_cast<unsigned long long>(stats.dropped), static_cast<unsigned long long>(publisher.channelDropped()));
        }
    }

    publisher.markClosing();
    camera.stop();
    publisher.stop();
    std::fprintf(stderr, "[camera_server] 已停止，共享内存通道已清理\n");
    return exit_code;
}

}  // namespace

int main(int argc, char** argv) {
    std::string config_path = "config/camera.yaml";
    bool check_config = false;
    std::string vio_override;
    std::string color_override;
    int hz_override = -1;
    int ready_fd = -1;
    for (int index = 1; index < argc; ++index) {
        const std::string arg = argv[index];
        if (arg == "-h" || arg == "--help") {
            usage(argv[0]);
            return 0;
        }
        if (arg == "--check-config") {
            check_config = true;
            continue;
        }
        if (index + 1 >= argc) {
            std::fprintf(stderr, "[camera_server] 参数缺少值: %s\n", arg.c_str());
            return 2;
        }
        const std::string value = argv[++index];
        if (arg == "--config") {
            config_path = value;
        } else if (arg == "--vio-channel") {
            vio_override = value;
        } else if (arg == "--color-channel") {
            color_override = value;
        } else if (arg == "--color-max-hz") {
            hz_override = std::atoi(value.c_str());
        } else if (arg == "--ready-fd") {
            const auto end = value.data() + value.size();
            const auto parsed = std::from_chars(value.data(), end, ready_fd);
            if (parsed.ec != std::errc{} || parsed.ptr != end || ready_fd <= STDERR_FILENO || fcntl(ready_fd, F_GETFD) == -1) {
                std::fprintf(stderr, "[camera_server] 无效的就绪通知描述符\n");
                return 2;
            }
        } else {
            std::fprintf(stderr, "[camera_server] 未知参数: %s\n", arg.c_str());
            usage(argv[0]);
            return 2;
        }
    }

    ServerConfig cfg;
    std::string error;
    YAML::Node root;
    try {
        root = YAML::LoadFile(locateConfig(config_path));
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[camera_server] 读取配置失败: %s\n", e.what());
        return 2;
    }
    if (!loadConfig(root, cfg, error)) {
        std::fprintf(stderr, "[camera_server] %s\n", error.c_str());
        return 2;
    }
    if (!vio_override.empty()) {
        cfg.publisher.vio_name = vio_override;
    }
    if (!color_override.empty()) {
        cfg.publisher.color_name = color_override;
    }
    if (hz_override >= 0) {
        cfg.publisher.color_max_hz = hz_override;
        cfg.uvc.color_hz = hz_override;
    }
    if (check_config) {
        std::printf("[camera_server] 配置有效: backend=uvc device=%s source=%dx%d@%d output=%s %dx%d stereo=%d imu=%d depth=0 vio=%s color=%s color_hz=%d\n",
                    cfg.uvc.device.c_str(), cfg.uvc.width, cfg.uvc.height, cfg.uvc.fps, pure_uav::uvcViewName(cfg.uvc.view), cfg.uvc.outputWidth(), cfg.uvc.outputHeight(),
                    cfg.uvc.view == pure_uav::UvcView::stereo ? 1 : 0, cfg.uvc.embedded_imu ? 1 : 0, cfg.publisher.vio_name.c_str(), cfg.publisher.color_name.c_str(), cfg.publisher.color_max_hz);
        return 0;
    }

    // 在启动相机后端内部采集/解码线程前绑定相机服务核簇，避免与 VIO 争抢同一核心。
    pure_uav::applyCpuAffinityFromEnv("PURE_CAM_CPUS", "camera_server");

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::signal(SIGPIPE, SIG_IGN);

    const int lock_fd = shm_open("/pure_uav_camera_server_lock", O_CREAT | O_RDONLY, 0644);
    if (lock_fd < 0) {
        std::fprintf(stderr, "[camera_server] 无法打开相机服务锁: %s\n", std::strerror(errno));
        return 1;
    }
    if (flock(lock_fd, LOCK_EX | LOCK_NB) != 0) {
        std::fprintf(stderr, "[camera_server] 无法独占相机服务（已有服务运行时请使用 --external-camera）: %s\n", std::strerror(errno));
        close(lock_fd);
        return 1;
    }

    FramePublisher publisher;
    if (!publisher.create(cfg.publisher, &error)) {
        std::fprintf(stderr, "[camera_server] 创建共享内存通道失败: %s\n", error.c_str());
        close(lock_fd);
        return 1;
    }
    std::fprintf(stderr, "[camera_server] 通道已创建: %s / %s（等待相机就绪）\n", cfg.publisher.vio_name.c_str(), cfg.publisher.color_name.c_str());

    UvcCamera camera;
    const int exit_code = runCameraService(camera, cfg, publisher, ready_fd);
    close(lock_fd);
    return exit_code;
}
