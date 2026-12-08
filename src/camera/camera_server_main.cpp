// 唯一相机采集进程：按配置选择 Orbbec、UVC 或 Intel RealSense，只在这里初始化设备。
// main 内的 VIO（或独立 vio_live）与 detect_rt 从两条共享内存通道取帧。
#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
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
#include "orbbec_camera.hpp"
#include "realsense_camera.hpp"
#include "uvc_camera.hpp"

namespace {
using pure_uav::OrbbecCamera;
using pure_uav::RealSenseCamera;
using pure_uav::UvcCamera;
using pure_uav::camera::FramePublisher;
using pure_uav::camera::PublisherConfig;
using pure_uav::camera::StreamMeta;

volatile std::sig_atomic_t interrupted = 0;
void onSignal(int /*unused*/) {
    interrupted = 1;
}

struct ServerConfig {
    std::string backend = "orbbec";
    OrbbecCamera::Config camera;
    UvcCamera::Config uvc;
    RealSenseCamera::Config realsense;
    PublisherConfig publisher;
    double status_period_s = 1.0;
    int ready_timeout_ms = 5000;
};

void usage(const char* name) {
    std::fprintf(stderr,
                 "用法: %s [选项]\n"
                 "  相机服务：独占 Orbbec/UVC/RealSense 采集，向 VIO / 检测分发共享内存帧。\n"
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
        if (out.backend != "orbbec" && out.backend != "uvc" && out.backend != "realsense") {
            error = "config/camera.yaml: camera.backend must be 'orbbec', 'uvc' or 'realsense'";
            return false;
        }
        read(cam, "width", out.camera.width);
        read(cam, "height", out.camera.height);
        read(cam, "fps", out.camera.fps);
        read(cam, "use_depth", out.camera.use_depth);
        read(cam, "range_color_calibration_path", out.camera.range_color_calibration_path);
        read(cam, "aggregate_mode", out.camera.aggregate_mode);
        read(cam, "auto_exposure", out.camera.auto_exposure);
        read(cam, "exposure", out.camera.exposure);
        read(cam, "gain", out.camera.gain);
        read(cam, "white_balance", out.camera.white_balance);
        read(cam, "warmup_frames", out.camera.warmup_frames);
        read(cam, "auto_tune_exposure", out.camera.auto_tune_exposure);
        read(cam, "tune_expected_rate_dps", out.camera.tune_expected_rate_dps);
        read(cam, "tune_blur_budget_px", out.camera.tune_blur_budget_px);
        read(cam, "tune_max_exposure_ms", out.camera.tune_max_exposure_ms);
        read(cam, "tune_max_gain", out.camera.tune_max_gain);
        read(cam, "tune_allow_dark", out.camera.tune_allow_dark);
        read(cam, "retune_interval_s", out.camera.retune_interval_s);
        if (!std::isfinite(out.camera.retune_interval_s) || out.camera.retune_interval_s <= 0.0) {
            error = "config/camera.yaml: camera.retune_interval_s must be finite and > 0";
            return false;
        }

        out.uvc.width = out.camera.width;
        out.uvc.height = out.camera.height;
        out.uvc.fps = out.camera.fps;
        out.uvc.warmup_frames = out.camera.warmup_frames;
        if (out.backend == "uvc") {
            read(cam, "device", out.uvc.device);
            std::string pixel_format = "mjpg";
            read(cam, "pixel_format", pixel_format);
            if (!pure_uav::parseUvcPixelFormat(pixel_format, &out.uvc.pixel_format)) {
                error = "config/camera.yaml: camera.pixel_format must be MJPG or YUYV";
                return false;
            }
            std::string view = "left";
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
            int view_w = 0, view_h = 0;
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
            if (out.camera.use_depth) {
                error = "config/camera.yaml: UVC backend requires use_depth: false";
                return false;
            }
            if (!out.camera.range_color_calibration_path.empty()) {
                error = "config/camera.yaml: UVC capture-only backend does not accept range calibration";
                return false;
            }
            if (!UvcCamera::validateConfig(out.uvc, &error)) {
                return false;
            }
        } else if (out.backend == "realsense") {
            out.realsense.width = out.camera.width;
            out.realsense.height = out.camera.height;
            out.realsense.fps = out.camera.fps;
            out.realsense.use_depth = out.camera.use_depth;
            out.realsense.warmup_frames = out.camera.warmup_frames;
            read(cam, "serial_number", out.realsense.serial_number);
            std::string rs_output = "ir_stereo";
            read(cam, "output", rs_output);
            if (!pure_uav::parseRealSenseOutput(rs_output, &out.realsense.output)) {
                error = "config/camera.yaml: RealSense camera.output must be ir_stereo, ir_left or color";
                return false;
            }
            read(cam, "depth_width", out.realsense.depth_width);
            read(cam, "depth_height", out.realsense.depth_height);
            read(cam, "depth_fps", out.realsense.depth_fps);
            read(cam, "color_width", out.realsense.color_width);
            read(cam, "color_height", out.realsense.color_height);
            read(cam, "color_fps", out.realsense.color_fps);
            read(cam, "enable_imu", out.realsense.enable_imu);
            read(cam, "gyro_fps", out.realsense.gyro_fps);
            read(cam, "accel_fps", out.realsense.accel_fps);
            read(cam, "emitter_enabled", out.realsense.emitter_enabled);
            readOptional(cam, "laser_power", out.realsense.laser_power);
            readOptional(cam, "auto_exposure", out.realsense.auto_exposure);
            readOptional(cam, "exposure", out.realsense.exposure);
            readOptional(cam, "gain", out.realsense.gain);
            readOptional(cam, "auto_exposure_limit_us", out.realsense.auto_exposure_limit_us);
            readOptional(cam, "auto_gain_limit", out.realsense.auto_gain_limit);
            readOptional(cam, "color_auto_exposure", out.realsense.color_auto_exposure);
            readOptional(cam, "color_exposure", out.realsense.color_exposure);
            readOptional(cam, "color_gain", out.realsense.color_gain);
            readOptional(cam, "color_auto_white_balance", out.realsense.color_auto_white_balance);
            readOptional(cam, "color_white_balance", out.realsense.color_white_balance);
            read(cam, "global_time_enabled", out.realsense.global_time_enabled);
            out.realsense.range_color_calibration_path = out.camera.range_color_calibration_path;
            if (!out.realsense.range_color_calibration_path.empty()) {
                out.realsense.range_color_calibration_path = locateConfig(out.realsense.range_color_calibration_path);
                pure_uav::RangeCameraModel checked;
                if (!pure_uav::loadRangeColorCalibration(out.realsense.range_color_calibration_path, out.realsense.width, out.realsense.height, checked, &error)) {
                    return false;
                }
            }
        } else if (!out.camera.range_color_calibration_path.empty()) {
            out.camera.range_color_calibration_path = locateConfig(out.camera.range_color_calibration_path);
            pure_uav::RangeCameraModel checked;
            if (!pure_uav::loadRangeColorCalibration(out.camera.range_color_calibration_path, out.camera.width, out.camera.height, checked, &error)) {
                return false;
            }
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

        // UVC / RealSense 只在彩色通道真正需要时采集/解码 BGR（VIO 每帧只用灰度）。
        if (out.backend == "uvc") {
            out.uvc.color_hz = out.publisher.color_max_hz;
        } else if (out.backend == "realsense") {
            out.realsense.color_hz = out.publisher.color_max_hz;
            if (!RealSenseCamera::validateConfig(out.realsense, &error)) {
                return false;
            }
        }

        const YAML::Node runtime = root["runtime"];
        read(runtime, "status_period_s", out.status_period_s);

        if (out.camera.width < 320 || out.camera.width > 4096 || out.camera.height < 240 || out.camera.height > 2160 || out.camera.fps < 1 || out.camera.fps > 120) {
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
        if (out.backend == "uvc") {
            const size_t output_pixels = static_cast<size_t>(out.uvc.outputWidth()) * static_cast<size_t>(out.uvc.outputHeight());
            const bool encoded_stitched = out.uvc.view == pure_uav::UvcView::stitched && out.uvc.pixel_format == pure_uav::ColorEncoding::jpeg;
            if (output_pixels > out.publisher.vio_payload_bytes || (!encoded_stitched && output_pixels * 3U > out.publisher.color_payload_bytes)) {
                error = "config/camera.yaml: UVC output exceeds configured shared-memory slots";
                return false;
            }
        } else if (out.backend == "realsense") {
            const size_t pixels = static_cast<size_t>(out.realsense.width) * static_cast<size_t>(out.realsense.height);
            const size_t depth_bytes = out.realsense.use_depth ? static_cast<size_t>(out.realsense.effectiveDepthWidth()) * static_cast<size_t>(out.realsense.effectiveDepthHeight()) * sizeof(uint16_t) : 0U;
            const size_t imu_bytes = out.realsense.enable_imu ? pure_uav::camera::kMaxImuSamplesPerFrame * sizeof(pure_uav::camera::ShmImuSample) : 0U;
            const size_t vio_need = pixels * (out.realsense.stereoEnabled() ? 2U : 1U) + imu_bytes + depth_bytes;
            const size_t color_need = depth_bytes + (out.realsense.colorEnabled() ? pixels * 3U : 0U);
            if (vio_need > out.publisher.vio_payload_bytes || color_need > out.publisher.color_payload_bytes) {
                error = "config/camera.yaml: RealSense output exceeds configured shared-memory slots";
                return false;
            }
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

StreamMeta buildStreamMeta(const ServerConfig& cfg, const OrbbecCamera& camera) {
    StreamMeta meta;
    meta.width = static_cast<uint32_t>(cfg.camera.width);
    meta.height = static_cast<uint32_t>(cfg.camera.height);
    meta.fps = static_cast<uint32_t>(cfg.camera.fps);
    meta.has_depth = cfg.camera.use_depth ? 1U : 0U;
    // 实际编码格式逐帧写在 FrameMeta.color_encoding；这里只给期望值。
    meta.color_encoding = static_cast<uint32_t>(pure_uav::ColorEncoding::jpeg);

    const auto range = camera.rangeCalibration();
    meta.range_calibration_valid = range.valid() ? 1U : 0U;
    meta.color_fx = range.color.fx;
    meta.color_fy = range.color.fy;
    meta.color_cx = range.color.cx;
    meta.color_cy = range.color.cy;
    std::copy(range.depth.distortion.begin(), range.depth.distortion.end(), meta.depth_distortion);
    std::copy(range.color.distortion.begin(), range.color.distortion.end(), meta.color_distortion);
    const auto depth = camera.depthInfo();
    meta.fx = depth.fx;
    meta.fy = depth.fy;
    meta.cx = depth.cx;
    meta.cy = depth.cy;
    meta.depth_width = static_cast<uint32_t>(depth.width);
    meta.depth_height = static_cast<uint32_t>(depth.height);
    for (int index = 0; index < 9; ++index) {
        meta.R_c2d[index] = depth.R_c2d[index];
    }
    for (int index = 0; index < 3; ++index) {
        meta.t_mm[index] = depth.t_mm[index];
    }
    return meta;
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

StreamMeta buildRealSenseStreamMeta(const ServerConfig& cfg, const RealSenseCamera& camera) {
    StreamMeta meta;
    meta.width = static_cast<uint32_t>(cfg.realsense.width);
    meta.height = static_cast<uint32_t>(cfg.realsense.height);
    meta.fps = static_cast<uint32_t>(cfg.realsense.fps);
    meta.has_depth = cfg.realsense.use_depth ? 1U : 0U;
    meta.has_stereo = cfg.realsense.stereoEnabled() ? 1U : 0U;
    meta.has_imu = cfg.realsense.enable_imu ? 1U : 0U;
    meta.color_encoding = static_cast<uint32_t>(pure_uav::ColorEncoding::bgr);

    const auto range = camera.rangeCalibration();
    meta.range_calibration_valid = range.valid() ? 1U : 0U;
    meta.color_fx = range.color.fx;
    meta.color_fy = range.color.fy;
    meta.color_cx = range.color.cx;
    meta.color_cy = range.color.cy;
    std::copy(range.depth.distortion.begin(), range.depth.distortion.end(), meta.depth_distortion);
    std::copy(range.color.distortion.begin(), range.color.distortion.end(), meta.color_distortion);

    const auto depth = camera.depthInfo();
    meta.fx = depth.fx;
    meta.fy = depth.fy;
    meta.cx = depth.cx;
    meta.cy = depth.cy;
    meta.depth_width = static_cast<uint32_t>(depth.width);
    meta.depth_height = static_cast<uint32_t>(depth.height);
    for (int index = 0; index < 9; ++index) {
        meta.R_c2d[index] = depth.R_c2d[index];
    }
    for (int index = 0; index < 3; ++index) {
        meta.t_mm[index] = depth.t_mm[index];
    }
    return meta;
}

template <typename Camera, typename MetaBuilder>
int runCameraService(Camera& camera, const typename Camera::Config& camera_cfg, const ServerConfig& cfg, FramePublisher& publisher,
                     MetaBuilder meta_builder, int ready_fd) {
    std::string error;
    if (!camera.startWithFrames(camera_cfg, [&publisher](const pure_uav::CameraFrames& frames) { publisher.publish(frames); }, &error)) {
        std::fprintf(stderr, "[camera_server] 相机启动失败（设备可能被其他进程占用）: %s\n", error.c_str());
        publisher.stop();
        return 1;
    }

    const StreamMeta meta = meta_builder();
    publisher.activate(meta);
    std::fprintf(stderr, "[camera_server] 已就绪: backend=%s %ux%u@%u depth=%u fx=%.1f，两通道可连接\n", cfg.backend.c_str(), meta.width, meta.height, meta.fps, meta.has_depth, meta.fx);

    int exit_code = 0;
    if (ready_fd >= 0) {
        const char marker = 'R';
        ssize_t written;
        do {
            written = write(ready_fd, &marker, sizeof(marker));
        } while (written < 0 && errno == EINTR);
        close(ready_fd);
        if (written != static_cast<ssize_t>(sizeof(marker))) {
            std::fprintf(stderr, "[camera_server] 无法通知 main 相机就绪\n");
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
    int hz_override = 0;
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
    if (hz_override > 0) {
        cfg.publisher.color_max_hz = hz_override;
        if (cfg.backend == "uvc") {
            cfg.uvc.color_hz = hz_override;
        } else if (cfg.backend == "realsense") {
            cfg.realsense.color_hz = hz_override;
        }
    }
    if (check_config) {
        if (cfg.backend == "uvc") {
            std::printf("[camera_server] 配置有效: backend=uvc device=%s source=%dx%d@%d output=%s %dx%d depth=0 vio=%s color=%s color_hz=%d\n", cfg.uvc.device.c_str(), cfg.uvc.width, cfg.uvc.height, cfg.uvc.fps, pure_uav::uvcViewName(cfg.uvc.view), cfg.uvc.outputWidth(), cfg.uvc.outputHeight(),
                        cfg.publisher.vio_name.c_str(), cfg.publisher.color_name.c_str(), cfg.publisher.color_max_hz);
        } else if (cfg.backend == "realsense") {
            std::printf("[camera_server] 配置有效: backend=realsense output=%s %dx%d@%d depth=%d imu=%d(%d/%dHz) emitter=%d vio=%s color=%s color_hz=%d\n", pure_uav::realSenseOutputName(cfg.realsense.output), cfg.realsense.width, cfg.realsense.height, cfg.realsense.fps,
                        cfg.realsense.use_depth ? 1 : 0, cfg.realsense.enable_imu ? 1 : 0, cfg.realsense.gyro_fps, cfg.realsense.accel_fps, cfg.realsense.emitter_enabled ? 1 : 0, cfg.publisher.vio_name.c_str(), cfg.publisher.color_name.c_str(), cfg.publisher.color_max_hz);
        } else {
            std::printf("[camera_server] 配置有效: backend=orbbec %dx%d@%d depth=%d vio=%s color=%s color_hz=%d retune_interval_s=%g\n", cfg.camera.width, cfg.camera.height, cfg.camera.fps, cfg.camera.use_depth ? 1 : 0,
                        cfg.publisher.vio_name.c_str(), cfg.publisher.color_name.c_str(), cfg.publisher.color_max_hz, cfg.camera.retune_interval_s);
        }
        return 0;
    }

    // 在启动相机后端内部采集/解码线程前绑定相机服务核簇，避免与 vio_live 争抢同一核心。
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
        std::fprintf(stderr, "[camera_server] 无法独占相机服务（已有服务运行时请使用 main --external-camera）: %s\n", std::strerror(errno));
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

    int exit_code = 0;
    if (cfg.backend == "uvc") {
        UvcCamera camera;
        exit_code = runCameraService(camera, cfg.uvc, cfg, publisher, [&cfg] { return buildUvcStreamMeta(cfg); }, ready_fd);
    } else if (cfg.backend == "realsense") {
        RealSenseCamera camera;
        exit_code = runCameraService(camera, cfg.realsense, cfg, publisher, [&cfg, &camera] { return buildRealSenseStreamMeta(cfg, camera); }, ready_fd);
    } else {
        OrbbecCamera camera;
        exit_code = runCameraService(camera, cfg.camera, cfg, publisher, [&cfg, &camera] { return buildStreamMeta(cfg, camera); }, ready_fd);
    }
    close(lock_fd);
    return exit_code;
}
