// 台架/电脑直连入口：只吃相机（camera_server 的 V3 通道），完全不依赖飞控。
//
// 与 vio_live 的区别：
//   - 不打开串口、不发 ODOMETRY、不等心跳；也没有飞控 IMU。
//   - 时基用 VioRuntime 的相机时钟路径（帧内 IMU + 曝光中点 → 主机 Unix）。
//   - 复用已经验证过的 VioRuntime / ShmCameraSource / VioEstimator，不复制时间逻辑。
//
// 三种用法：
//   1) 实时（默认自动拉起 camera_server，使用 config/camera.yaml）：
//        ./bin/vio_bench
//   2) 实时 + 录制双目/IMU（标定完调参复盘用）：
//        ./bin/vio_bench --record out/rec1
//   3) 回放录制数据（不需要相机、不需要 camera_server）：
//        ./bin/vio_bench --replay out/rec1
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

#include "camera_config.hpp"
#include "camera_frame.hpp"
#include "camera_server_process.hpp"
#include "pure_uav/vio_estimator.hpp"
#include "pure_uav/vio_runtime.hpp"
#include "shm_camera_source.hpp"

namespace {
namespace fs = std::filesystem;
std::atomic<bool> g_stop{false};
void onSignal(int) {
    g_stop.store(true);
}

int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// 没有飞控时的空 IMU 源：VioRuntime 仍需要这个接口，但相机内置 IMU 模式下
// 它只提供会话号/解锁状态；这里一律给"未解锁 + 无样本"。
class NullImuSource final : public pure_uav::VioImuSource {
  public:
    bool pop(TimedImu& /*out*/) override {
        return false;
    }
    uint64_t session() const override {
        return 0;
    }
    bool armed() const override {
        return false;
    }
    uint64_t dropped() const override {
        return 0;
    }
};

struct RecordItem {
    cv::Mat left;
    cv::Mat right;
    uint64_t seq = 0;
    int64_t host_ns = 0;
    int64_t device_us = 0;
    int64_t exposure_mid_us = 0;
    std::vector<pure_uav::CameraImuSample> imu;
};

// 异步录制：VIO 线程只入队（有界，丢旧），写盘在独立线程完成。
// 目录格式：
//   images.csv: seq,host_ns,device_us,exposure_mid_us,cam0,cam1
//   imu.csv:    device_us,ax,ay,az,gx,gy,gz
//   cam0/*.jpg, cam1/*.jpg
class Recorder {
  public:
    ~Recorder() {
        close();
    }
    bool open(const std::string& dir, std::string& error) {
        std::error_code ec;
        if (fs::exists(fs::path(dir) / "images.csv")) {
            error = "录制目录已存在 images.csv，拒绝覆盖: " + dir;
            return false;
        }
        fs::create_directories(fs::path(dir) / "cam0", ec);
        fs::create_directories(fs::path(dir) / "cam1", ec);
        images_ = std::fopen((fs::path(dir) / "images.csv").c_str(), "w");
        imus_ = std::fopen((fs::path(dir) / "imu.csv").c_str(), "w");
        if (images_ == nullptr || imus_ == nullptr) {
            error = "无法创建录制文件: " + dir;
            return false;
        }
        std::fprintf(images_, "seq,host_ns,device_us,exposure_mid_us,cam0,cam1\n");
        std::fprintf(imus_, "device_us,ax,ay,az,gx,gy,gz\n");
        dir_ = dir;
        worker_ = std::thread([this] { run(); });
        return true;
    }

    void push(RecordItem&& item) {
        {
            std::scoped_lock lk(mutex_);
            item.seq = next_seq_++;
            if (queue_.size() >= 8) {
                queue_.pop_front();
                ++dropped_;
            }
            queue_.push_back(std::move(item));
        }
        cv_.notify_one();
    }

    void close() {
        if (worker_.joinable()) {
            {
                std::scoped_lock lk(mutex_);
                stop_ = true;
            }
            cv_.notify_one();
            worker_.join();
        }
        if (images_ != nullptr) {
            std::fclose(images_);
            images_ = nullptr;
        }
        if (imus_ != nullptr) {
            std::fclose(imus_);
            imus_ = nullptr;
        }
    }

    uint64_t dropped() {
        std::scoped_lock lk(mutex_);
        return dropped_;
    }
    uint64_t writeFailures() {
        std::scoped_lock lk(mutex_);
        return write_failures_;
    }

  private:
    void run() {
        while (true) {
            RecordItem item;
            {
                std::unique_lock<std::mutex> lk(mutex_);
                cv_.wait(lk, [this] { return stop_ || !queue_.empty(); });
                if (queue_.empty()) {
                    if (stop_) return;
                    continue;
                }
                item = std::move(queue_.front());
                queue_.pop_front();
            }
            char name0[40];
            char name1[40];
            std::snprintf(name0, sizeof(name0), "cam0/%08llu.jpg", static_cast<unsigned long long>(item.seq));
            std::snprintf(name1, sizeof(name1), "cam1/%08llu.jpg", static_cast<unsigned long long>(item.seq));
            if (!writeJpeg((fs::path(dir_) / name0).string(), item.left) || !writeJpeg((fs::path(dir_) / name1).string(), item.right)) {
                std::scoped_lock lk(mutex_);
                ++write_failures_;
                continue;
            }
            std::fprintf(images_, "%llu,%lld,%lld,%lld,%s,%s\n", static_cast<unsigned long long>(item.seq), static_cast<long long>(item.host_ns),
                         static_cast<long long>(item.device_us), static_cast<long long>(item.exposure_mid_us), name0, name1);
            for (const auto& sample : item.imu) {
                std::fprintf(imus_, "%llu,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n", static_cast<unsigned long long>(sample.device_us), sample.ax, sample.ay, sample.az,
                             sample.gx, sample.gy, sample.gz);
            }
        }
    }

    static bool writeJpeg(const std::string& path, const cv::Mat& image) {
        if (image.empty()) return false;
        std::vector<uchar> buf;
        const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, 90};
        if (!cv::imencode(".jpg", image, buf, params)) return false;
        std::FILE* file = std::fopen(path.c_str(), "wb");
        if (file == nullptr) return false;
        const size_t written = std::fwrite(buf.data(), 1, buf.size(), file);
        std::fclose(file);
        return written == buf.size();
    }

    std::string dir_;
    std::FILE* images_ = nullptr;
    std::FILE* imus_ = nullptr;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<RecordItem> queue_;
    std::thread worker_;
    bool stop_ = false;
    uint64_t next_seq_ = 0;
    uint64_t dropped_ = 0;
    uint64_t write_failures_ = 0;
};

// 在真实相机源外面套一层：VIO 消费照旧，顺带把帧和 IMU 入队录制。
class TeeFrameSource final : public pure_uav::VioFrameSource {
  public:
    TeeFrameSource(pure_uav::VioFrameSource& inner, Recorder* recorder) : inner_(inner), recorder_(recorder) {
    }
    bool pop(pure_uav::VioFrame& out, int timeout_ms) override {
        if (!inner_.pop(out, timeout_ms)) return false;
        if (recorder_ != nullptr) {
            RecordItem item;
            item.left = out.gray.clone();
            item.right = out.gray_right.clone();
            item.host_ns = out.host_ns;
            item.device_us = out.device_us;
            item.exposure_mid_us = out.exposure_mid_us;
            item.imu = out.imu;
            recorder_->push(std::move(item));
        }
        return true;
    }
    pure_uav::VioDepthInfo depthInfo() const override {
        return inner_.depthInfo();
    }
    void discardBefore(int64_t host_ns) override {
        inner_.discardBefore(host_ns);
    }
    bool cameraImu() const override {
        return inner_.cameraImu();
    }

  private:
    pure_uav::VioFrameSource& inner_;
    Recorder* recorder_;
};

// 回放：按录制时的 host 时间差实时放帧，IMU 按设备时间与曝光中点对齐喂入。
class ReplayFrameSource final : public pure_uav::VioFrameSource {
  public:
    bool open(const std::string& dir, std::string& error) {
        images_ = std::fopen((fs::path(dir) / "images.csv").c_str(), "r");
        imus_ = std::fopen((fs::path(dir) / "imu.csv").c_str(), "r");
        if (images_ == nullptr || imus_ == nullptr) {
            error = "回放目录缺少 images.csv / imu.csv: " + dir;
            return false;
        }
        dir_ = dir;
        char line[512];
        bool header = true;
        while (std::fgets(line, sizeof(line), imus_) != nullptr) {
            if (header) {
                header = false;
                continue;
            }
            unsigned long long device_us = 0;
            float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
            if (std::sscanf(line, "%llu,%f,%f,%f,%f,%f,%f", &device_us, &ax, &ay, &az, &gx, &gy, &gz) != 7) continue;
            imu_.push_back({device_us, ax, ay, az, gx, gy, gz});
        }
        header = true;
        while (std::fgets(line, sizeof(line), images_) != nullptr) {
            if (header) {
                header = false;
                continue;
            }
            unsigned long long seq = 0;
            unsigned long long host_ns = 0;
            long long device_us = 0;
            long long exposure_mid_us = 0;
            char cam0[128] = {0};
            char cam1[128] = {0};
            if (std::sscanf(line, "%llu,%llu,%lld,%lld,%127[^,],%127s", &seq, &host_ns, &device_us, &exposure_mid_us, cam0, cam1) != 6) continue;
            frames_.push_back({cam0, cam1, host_ns, exposure_mid_us});
        }
        if (frames_.empty()) {
            error = "回放数据集没有图像帧: " + dir;
            return false;
        }
        start_host_ns_ = static_cast<int64_t>(frames_.front().host_ns);
        return true;
    }

    bool pop(pure_uav::VioFrame& out, int timeout_ms) override {
        (void)timeout_ms;
        if (index_ >= frames_.size()) return false;
        const Frame& frame = frames_[index_];
        // 按录制时的 host 时间差实时放帧，保留原本的相机节奏。
        const int64_t target = start_wall_ns_ + (static_cast<int64_t>(frame.host_ns) - start_host_ns_);
        while (!g_stop.load() && steadyNowNs() < target) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (g_stop.load()) return false;
        out = {};
        out.gray = cv::imread((fs::path(dir_) / frame.cam0).string(), cv::IMREAD_GRAYSCALE);
        out.gray_right = cv::imread((fs::path(dir_) / frame.cam1).string(), cv::IMREAD_GRAYSCALE);
        if (out.gray.empty() || out.gray_right.empty()) {
            ++index_;
            return true;  // 跳过坏帧，别让一次读失败结束回放
        }
        out.host_ns = steadyNowNs();
        out.device_us = frame.exposure_mid_us;
        out.exposure_mid_us = frame.exposure_mid_us;
        while (imu_index_ < imu_.size() && imu_[imu_index_].device_us <= static_cast<uint64_t>(frame.exposure_mid_us)) {
            const auto& s = imu_[imu_index_++];
            pure_uav::CameraImuSample sample;
            sample.device_us = s.device_us;
            sample.ax = s.ax;
            sample.ay = s.ay;
            sample.az = s.az;
            sample.gx = s.gx;
            sample.gy = s.gy;
            sample.gz = s.gz;
            out.imu.push_back(sample);
        }
        ++index_;
        return true;
    }

    pure_uav::VioDepthInfo depthInfo() const override {
        return {};
    }
    void discardBefore(int64_t /*host_ns*/) override {
    }
    bool cameraImu() const override {
        return true;
    }
    bool finished() const {
        return index_ >= frames_.size();
    }

  private:
    struct Frame {
        std::string cam0;
        std::string cam1;
        uint64_t host_ns = 0;
        int64_t exposure_mid_us = 0;
    };
    struct Imu {
        uint64_t device_us = 0;
        float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    };
    std::string dir_;
    std::FILE* images_ = nullptr;
    std::FILE* imus_ = nullptr;
    std::vector<Frame> frames_;
    std::vector<Imu> imu_;
    size_t index_ = 0;
    size_t imu_index_ = 0;
    int64_t start_host_ns_ = 0;
    int64_t start_wall_ns_ = steadyNowNs();
};

struct Options {
    std::string camera_config = pure_uav::camera::kDefaultCameraConfig;
    std::string channel;
    int shm_timeout_ms = -1;
    double duration_s = 0.0;
    std::string tum_out;
    std::string csv_out;
    std::string record_dir;
    std::string replay_dir;
    bool external_camera = false;
    bool view = false;
    bool static_init = false;
    bool init_vel_zero = true;
    bool online_timeoffset = false;
    double itb_rpy[3] = {0.0, 0.0, 0.0};
};

std::string defaultRecordDir() {
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local);
    std::string base = std::string("out/rec_") + stamp;
    if (!fs::exists(base)) {
        return base;
    }
    for (int n = 1; n < 1000; ++n) {
        char suffix[16];
        std::snprintf(suffix, sizeof(suffix), "_%02d", n);
        std::string cand = base + suffix;
        if (!fs::exists(cand)) {
            return cand;
        }
    }
    return base;
}

void usage(const char* argv0) {
    std::printf(
        "用法: %s [选项]\n"
        "  --camera-config FILE  相机配置（默认 config/camera.yaml）\n"
        "  --channel NAME        覆盖 VIO 共享内存名（默认取配置）\n"
        "  --shm-timeout-ms N    等待相机通道就绪的毫秒数\n"
        "  --duration S          运行秒数（0 = 一直跑）\n"
        "  --tum PATH            轨迹输出（TUM）\n"
        "  --csv PATH            位姿 CSV 输出\n"
        "  --record [DIR]        录制双目灰度 + IMU（省略 DIR 时自动命名为 out/rec_<时间戳>）\n"
        "  --replay DIR          回放录制数据（不打开相机、不启动 camera_server）\n"
        "  --external-camera     使用已运行的 camera_server（默认自动拉起）\n"
        "  -v, --view            打开实时轨迹窗口（俯视 XY + 高度曲线；c 清空，q/Esc 退出）\n"
        "  --static-init         使用静态初始化（先静置 1~2 秒，再移动；倾角与零偏更准）\n"
        "  --imu-to-body-rpy R P Y  IMU→机体安装角（度）\n"
        "  --help\n",
        argv0);
}

bool parseArgs(int argc, char** argv, Options& out) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "%s 缺少参数\n", name);
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--camera-config") {
            out.camera_config = value("--camera-config");
        } else if (arg == "--channel") {
            out.channel = value("--channel");
        } else if (arg == "--shm-timeout-ms") {
            out.shm_timeout_ms = std::atoi(value("--shm-timeout-ms"));
        } else if (arg == "--duration") {
            out.duration_s = std::atof(value("--duration"));
        } else if (arg == "--tum") {
            out.tum_out = value("--tum");
        } else if (arg == "--csv") {
            out.csv_out = value("--csv");
        } else if (arg == "--record") {
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                out.record_dir = argv[++i];
            } else {
                out.record_dir = defaultRecordDir();
            }
        } else if (arg == "--replay") {
            out.replay_dir = value("--replay");
        } else if (arg == "--external-camera") {
            out.external_camera = true;
        } else if (arg == "--view" || arg == "-v") {
            out.view = true;
        } else if (arg == "--static-init") {
            out.static_init = true;
        } else if (arg == "--imu-to-body-rpy") {
            for (double& v : out.itb_rpy) {
                v = std::atof(value("--imu-to-body-rpy"));
            }
        } else if (arg == "--help" || arg == "-h") {
            usage(argv[0]);
            std::exit(0);
        } else {
            std::fprintf(stderr, "未知参数: %s\n", arg.c_str());
            return false;
        }
    }
    return true;
}

Eigen::Matrix3d rpyDegToMatrix(double roll, double pitch, double yaw) {
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double cr = std::cos(roll * kDegToRad), sr = std::sin(roll * kDegToRad);
    const double cp = std::cos(pitch * kDegToRad), sp = std::sin(pitch * kDegToRad);
    const double cy = std::cos(yaw * kDegToRad), sy = std::sin(yaw * kDegToRad);
    Eigen::Matrix3d R;
    R << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
         sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
         -sp,     cp * sr,                cp * cr;
    return R;
}

// 轻量实时轨迹窗口（纯 OpenCV highgui，不依赖 ROS2；仅在 --view/-v 时启用）。
// 布局 960x620：左侧 640x620 俯视 XY（+X 朝上，+Y 朝右），右侧上 320x280 高度曲线（-Z 朝上），下 320x340 实时数值。
class TrajView {
  public:
    static constexpr int kW = 960;
    static constexpr int kH = 620;
    static constexpr int kMapW = 640;
    static constexpr int kSideW = kW - kMapW;
    static constexpr int kAltH = 280;
    static constexpr size_t kMaxPts = 20000;

    bool open() {
        if (std::getenv("DISPLAY") == nullptr && std::getenv("WAYLAND_DISPLAY") == nullptr) {
            std::fprintf(stderr, "[bench] --view 已忽略：未检测到桌面环境（DISPLAY/WAYLAND_DISPLAY 为空）\n");
            return false;
        }
        try {
            cv::namedWindow(kWin, cv::WINDOW_NORMAL);
            cv::resizeWindow(kWin, kW, kH);
            opened_ = true;
            return true;
        } catch (const std::exception& e) {
            std::fprintf(stderr, "[bench] 打开实时轨迹窗口失败: %s\n", e.what());
            return false;
        }
    }

    void close() {
        if (opened_) {
            cv::destroyWindow(kWin);
            opened_ = false;
        }
    }

    void push(const pure_uav::VisionPose& p) {
        if (!trail_.empty()) {
            const auto& prev = trail_.back();
            const double dx = p.x - prev.x;
            const double dy = p.y - prev.y;
            const double dz = p.z - prev.z;
            path_len_ += std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        trail_.push_back({p.x, p.y, p.z});
        if (trail_.size() > kMaxPts) {
            trail_.pop_front();
        }
        last_pose_ = p;
        has_pose_ = true;
    }

    // 返回 false 表示用户按了 q / Esc 或关闭窗口。
    bool render(const pure_uav::VioRuntime::Stats& st, uint64_t poses, int features, int health, bool publishable) {
        if (!opened_) return true;
        cv::Mat canvas(kH, kW, CV_8UC3, cv::Scalar(22, 24, 28));

        // 分割线
        cv::line(canvas, {kMapW, 0}, {kMapW, kH}, cv::Scalar(58, 62, 70), 1);
        cv::line(canvas, {kMapW, kAltH}, {kW, kAltH}, cv::Scalar(58, 62, 70), 1);

        drawTopDown(canvas);
        drawAltitude(canvas);
        drawHud(canvas, st, poses, features, health, publishable);

        cv::imshow(kWin, canvas);
        const int key = cv::waitKey(1);
        if (key == 'q' || key == 'Q' || key == 27) {
            return false;
        }
        if (key == 'c' || key == 'C') {
            trail_.clear();
            path_len_ = 0.0;
        }
        const double visible = cv::getWindowProperty(kWin, cv::WND_PROP_VISIBLE);
        if (visible >= 1.0) {
            seen_visible_ = true;
        } else if (seen_visible_ && visible >= 0.0) {
            return false;
        }
        return true;
    }

  private:
    struct Pt {
        double x, y, z;
    };

    static constexpr const char* kWin = "vio_bench - Live Trajectory";
    bool opened_ = false;
    bool seen_visible_ = false;
    bool has_pose_ = false;
    pure_uav::VisionPose last_pose_{};
    std::deque<Pt> trail_;
    double path_len_ = 0.0;

    void drawTopDown(cv::Mat& canvas) const {
        const int pad = 44;
        const int plot_w = kMapW - 2 * pad;
        const int plot_h = kH - 2 * pad;

        double min_x = -0.5, max_x = 0.5, min_y = -0.5, max_y = 0.5;
        for (const auto& pt : trail_) {
            min_x = std::min(min_x, pt.x);
            max_x = std::max(max_x, pt.x);
            min_y = std::min(min_y, pt.y);
            max_y = std::max(max_y, pt.y);
        }
        const double cx = 0.5 * (min_x + max_x);
        const double cy = 0.5 * (min_y + max_y);
        const double span = std::max({1.0, (max_x - min_x) * 1.2, (max_y - min_y) * 1.2});
        const double px_per_m = std::min(plot_w, plot_h) / span;

        // LOCAL_FRD：+X 朝上（前），+Y 朝右（右）
        const auto toPx = [&](double x, double y) -> cv::Point {
            const int u = static_cast<int>(std::lround(kMapW * 0.5 + (y - cy) * px_per_m));
            const int v = static_cast<int>(std::lround(kH * 0.5 - (x - cx) * px_per_m));
            return {u, v};
        };

        // 自动网格间距（0.1 / 0.2 / 0.5 / 1 / 2 / 5 / 10 m）
        double step = 0.1;
        for (double cand : {0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0}) {
            if (cand * px_per_m >= 55.0) {
                step = cand;
                break;
            }
        }
        const int gx0 = static_cast<int>(std::floor((cy - span) / step));
        const int gx1 = static_cast<int>(std::ceil((cy + span) / step));
        const int gy0 = static_cast<int>(std::floor((cx - span) / step));
        const int gy1 = static_cast<int>(std::ceil((cx + span) / step));
        for (int g = gx0; g <= gx1; ++g) {
            const cv::Point p = toPx(cx, g * step);
            if (p.x >= 0 && p.x < kMapW) {
                cv::line(canvas, {p.x, 0}, {p.x, kH}, g == 0 ? cv::Scalar(70, 75, 85) : cv::Scalar(38, 40, 46), 1);
            }
        }
        for (int g = gy0; g <= gy1; ++g) {
            const cv::Point p = toPx(g * step, cy);
            if (p.y >= 0 && p.y < kH) {
                cv::line(canvas, {0, p.y}, {kMapW - 1, p.y}, g == 0 ? cv::Scalar(70, 75, 85) : cv::Scalar(38, 40, 46), 1);
            }
        }

        // 原点十字
        const cv::Point origin = toPx(0.0, 0.0);
        if (origin.x >= 0 && origin.x < kMapW && origin.y >= 0 && origin.y < kH) {
            cv::circle(canvas, origin, 5, cv::Scalar(80, 220, 120), -1, cv::LINE_AA);
        }

        // 轨迹线（青色到亮黄渐变）
        const size_t n = trail_.size();
        for (size_t i = 1; i < n; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(std::max<size_t>(1, n - 1));
            const cv::Scalar col(static_cast<int>(220 * (1.0 - 0.7 * t)), static_cast<int>(180 + 75 * t), static_cast<int>(60 + 195 * t));
            cv::line(canvas, toPx(trail_[i - 1].x, trail_[i - 1].y), toPx(trail_[i].x, trail_[i].y), col, 2, cv::LINE_AA);
        }

        // 当前位姿与航向箭头
        if (has_pose_) {
            const cv::Point cur = toPx(last_pose_.x, last_pose_.y);
            const double qw = last_pose_.q[0], qx = last_pose_.q[1], qy = last_pose_.q[2], qz = last_pose_.q[3];
            const double yaw = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
            const cv::Point tip(cur.x + static_cast<int>(std::lround(18.0 * std::sin(yaw))),
                                cur.y - static_cast<int>(std::lround(18.0 * std::cos(yaw))));
            cv::arrowedLine(canvas, cur, tip, cv::Scalar(80, 90, 255), 2, cv::LINE_AA, 0, 0.35);
            cv::circle(canvas, cur, 4, cv::Scalar(255, 255, 255), -1, cv::LINE_AA);
        }

        // 标题与比例尺
        char title[96];
        std::snprintf(title, sizeof(title), "XY Top-Down (FRD: +X up, +Y right) | grid=%.1fm", step);
        cv::putText(canvas, title, {14, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(200, 205, 215), 1, cv::LINE_AA);
    }

    void drawAltitude(cv::Mat& canvas) const {
        const int x0 = kMapW + 16;
        const int y0 = 36;
        const int w = kSideW - 32;
        const int h = kAltH - 54;
        cv::putText(canvas, "Altitude H = -Z (m)", {x0, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(200, 205, 215), 1, cv::LINE_AA);
        cv::rectangle(canvas, {x0, y0, w, h}, cv::Scalar(55, 60, 68), 1);

        if (trail_.size() < 2) return;
        const size_t max_show = 400;
        const size_t start = trail_.size() > max_show ? trail_.size() - max_show : 0;
        double h_min = -0.3, h_max = 0.3;
        for (size_t i = start; i < trail_.size(); ++i) {
            const double alt = -trail_[i].z;
            h_min = std::min(h_min, alt);
            h_max = std::max(h_max, alt);
        }
        const double pad = std::max(0.1, (h_max - h_min) * 0.15);
        h_min -= pad;
        h_max += pad;

        const auto mapAlt = [&](size_t idx, double alt) -> cv::Point {
            const double tx = static_cast<double>(idx - start) / static_cast<double>(std::max<size_t>(1, trail_.size() - 1 - start));
            const double ty = (alt - h_min) / std::max(1e-6, h_max - h_min);
            return {x0 + static_cast<int>(std::lround(tx * (w - 2))) + 1,
                    y0 + h - 1 - static_cast<int>(std::lround(ty * (h - 2)))};
        };

        // 0m 参考线
        if (0.0 >= h_min && 0.0 <= h_max) {
            const int y_zero = mapAlt(start, 0.0).y;
            cv::line(canvas, {x0 + 1, y_zero}, {x0 + w - 2, y_zero}, cv::Scalar(65, 70, 78), 1);
        }
        for (size_t i = start + 1; i < trail_.size(); ++i) {
            cv::line(canvas, mapAlt(i - 1, -trail_[i - 1].z), mapAlt(i, -trail_[i].z), cv::Scalar(90, 215, 255), 2, cv::LINE_AA);
        }
        char rng[64];
        std::snprintf(rng, sizeof(rng), "[%.2f, %.2f] m", h_min, h_max);
        cv::putText(canvas, rng, {x0 + 6, y0 + 16}, cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(160, 165, 175), 1, cv::LINE_AA);
    }

    void drawHud(cv::Mat& canvas, const pure_uav::VioRuntime::Stats& st, uint64_t poses, int features, int health, bool publishable) const {
        const int x = kMapW + 16;
        int y = kAltH + 28;
        const int dy = 24;
        const auto put = [&](const char* text, cv::Scalar col = cv::Scalar(215, 220, 228)) {
            cv::putText(canvas, text, {x, y}, cv::FONT_HERSHEY_SIMPLEX, 0.48, col, 1, cv::LINE_AA);
            y += dy;
        };

        const char* status = publishable ? "TRACKING (OK)" : "WAITING INIT / CLOCK";
        put(status, publishable ? cv::Scalar(90, 235, 140) : cv::Scalar(90, 190, 255));

        char buf[96];
        if (has_pose_) {
            const auto& p = last_pose_;
            const double speed = std::sqrt(static_cast<double>(p.vx) * p.vx + static_cast<double>(p.vy) * p.vy + static_cast<double>(p.vz) * p.vz);
            const double dist0 = std::sqrt(static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y + static_cast<double>(p.z) * p.z);
            const double qw = p.q[0], qx = p.q[1], qy = p.q[2], qz = p.q[3];
            const double yaw_deg = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)) * 180.0 / 3.14159265358979323846;
            std::snprintf(buf, sizeof(buf), "X: %+.3f m   Y: %+.3f m", p.x, p.y);
            put(buf);
            std::snprintf(buf, sizeof(buf), "Z: %+.3f m   H: %+.3f m", p.z, -p.z);
            put(buf);
            std::snprintf(buf, sizeof(buf), "|V|: %.2f m/s   Yaw: %+.1f deg", speed, yaw_deg);
            put(buf);
            std::snprintf(buf, sizeof(buf), "Path: %.2f m   |P|: %.2f m", path_len_, dist0);
            put(buf);
        } else {
            put("Move camera smoothly to init...");
        }

        std::snprintf(buf, sizeof(buf), "Features: %d   Health: %d", features, health);
        put(buf);
        std::snprintf(buf, sizeof(buf), "Poses: %llu   Frames: %llu", static_cast<unsigned long long>(poses),
                      static_cast<unsigned long long>(st.frames_fed));
        put(buf);
        std::snprintf(buf, sizeof(buf), "Dropped: %llu", static_cast<unsigned long long>(st.frames_dropped));
        put(buf);

        y = kH - 16;
        cv::putText(canvas, "[c] clear trail   [q/Esc] quit", {x, y}, cv::FONT_HERSHEY_SIMPLEX, 0.44, cv::Scalar(140, 148, 160), 1, cv::LINE_AA);
    }
};

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    if (!parseArgs(argc, argv, opt)) {
        usage(argv[0]);
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    if (!opt.record_dir.empty() && !opt.replay_dir.empty()) {
        std::fprintf(stderr, "--record 与 --replay 不能同时使用\n");
        return 2;
    }

    pure_uav::camera::CaptureConfig capture;
    std::string error;
    if (!pure_uav::camera::loadCaptureConfig(opt.camera_config, capture, error)) {
        std::fprintf(stderr, "读取相机配置失败: %s\n", error.c_str());
        return 1;
    }

    pure_uav::VioEstimator::Options vio_opt;
    vio_opt.config_dir = capture.vio_config_dir;
    vio_opt.verbose = true;
    vio_opt.quiet_runtime = false;
    vio_opt.use_depth_init = false;  // 新相机没有原生深度
    vio_opt.static_init = opt.static_init;
    vio_opt.init_vel_zero = opt.init_vel_zero;
    vio_opt.estimate_camera_timeoffset = opt.online_timeoffset;
    vio_opt.R_imu_to_body = rpyDegToMatrix(opt.itb_rpy[0], opt.itb_rpy[1], opt.itb_rpy[2]);

    std::unique_ptr<Recorder> recorder;
    if (!opt.record_dir.empty()) {
        recorder = std::make_unique<Recorder>();
        if (!recorder->open(opt.record_dir, error)) {
            std::fprintf(stderr, "录制初始化失败: %s\n", error.c_str());
            return 1;
        }
        if (opt.tum_out.empty()) opt.tum_out = (fs::path(opt.record_dir) / "traj.tum").string();
        if (opt.csv_out.empty()) opt.csv_out = (fs::path(opt.record_dir) / "pose.csv").string();
        std::printf("[bench] 录制中 → %s（cam0/ cam1/ images.csv imu.csv traj.tum pose.csv）\n", opt.record_dir.c_str());
    }

    pure_uav::camera::CameraServerProcess camera_server;
    pure_uav::ShmCameraSource shm_camera;
    std::unique_ptr<ReplayFrameSource> replay;
    std::unique_ptr<TeeFrameSource> tee;
    pure_uav::VioFrameSource* source = nullptr;

    if (!opt.replay_dir.empty()) {
        replay = std::make_unique<ReplayFrameSource>();
        if (!replay->open(opt.replay_dir, error)) {
            std::fprintf(stderr, "回放初始化失败: %s\n", error.c_str());
            return 1;
        }
        source = replay.get();
        std::printf("[bench] 回放模式: %s\n", opt.replay_dir.c_str());
    } else {
        if (!opt.external_camera) {
            const int timeout_ms = opt.shm_timeout_ms >= 0 ? opt.shm_timeout_ms : capture.ready_timeout_ms;
            const std::string channel = opt.channel.empty() ? std::string(pure_uav::camera::kVioChannel) : opt.channel;
            if (!camera_server.start(opt.camera_config, channel, timeout_ms, g_stop, error)) {
                std::fprintf(stderr, "启动 camera_server 失败: %s\n", error.c_str());
                return 1;
            }
            std::printf("[bench] camera_server 已启动（%s）\n", opt.camera_config.c_str());
        }
        pure_uav::ShmCameraSource::Config cam_cfg;
        if (!opt.channel.empty()) cam_cfg.channel = opt.channel;
        cam_cfg.timeout_ms = opt.shm_timeout_ms >= 0 ? opt.shm_timeout_ms : capture.ready_timeout_ms;
        cam_cfg.config_dir = capture.vio_config_dir;
        cam_cfg.width = capture.width;
        cam_cfg.height = capture.height;
        cam_cfg.fps = capture.fps;
        cam_cfg.use_depth = false;
        if (!shm_camera.start(cam_cfg, &error)) {
            std::fprintf(stderr, "连接相机通道失败: %s\n", error.c_str());
            camera_server.stop();
            return 1;
        }
        const auto stream = shm_camera.streamMeta();
        std::printf("[bench] 相机通道已连接 %ux%u@%u stereo=%u imu=%u\n", stream.width, stream.height, stream.fps, stream.has_stereo, stream.has_imu);
        if (stream.has_imu == 0U || !shm_camera.cameraImu()) {
            std::fprintf(stderr, "[bench] 通道里没有内嵌 IMU：要求 camera.embedded_imu=true\n");
            shm_camera.stop();
            camera_server.stop();
            return 1;
        }
        tee = std::make_unique<TeeFrameSource>(shm_camera, recorder.get());
        source = tee.get();
    }

    pure_uav::VioPublicationPolicy policy;
    NullImuSource no_imu;
    pure_uav::VioRuntime runtime(vio_opt, no_imu, *source, policy);
    if (!runtime.start(&error)) {
        std::fprintf(stderr, "VIO 启动失败: %s\n", error.c_str());
        camera_server.stop();
        return 1;
    }

    std::FILE* tum = nullptr;
    std::FILE* csv = nullptr;
    if (!opt.tum_out.empty()) {
        tum = std::fopen(opt.tum_out.c_str(), "w");
        if (tum == nullptr) std::fprintf(stderr, "[WARN] 打不开 TUM 输出 %s\n", opt.tum_out.c_str());
    }
    if (!opt.csv_out.empty()) {
        csv = std::fopen(opt.csv_out.c_str(), "w");
        if (csv != nullptr) std::fprintf(csv, "unix_us,x,y,z,qw,qx,qy,qz,vx,vy,vz,features,health\n");
        else std::fprintf(stderr, "[WARN] 打不开 CSV 输出 %s\n", opt.csv_out.c_str());
    }

    TrajView view;
    const bool show_view = opt.view && view.open();

    const auto start_time = std::chrono::steady_clock::now();
    uint64_t last_pose_us = 0;
    uint64_t last_report_ns = 0;
    uint64_t poses = 0;
    int last_features = 0;
    int last_health = 0;
    bool has_last_pose = false;
    pure_uav::VisionPose last_pose{};
    while (!g_stop.load()) {
        pure_uav::VioPoseSnapshot snap;
        if (runtime.latestPose(snap) && snap.valid && snap.pose.timestamp_us != last_pose_us) {
            last_pose_us = snap.pose.timestamp_us;
            ++poses;
            last_features = snap.features;
            last_health = snap.health;
            last_pose = snap.pose;
            has_last_pose = true;
            const auto& p = snap.pose;
            if (show_view) {
                view.push(p);
            }
            if (tum != nullptr) {
                std::fprintf(tum, "%.6f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", static_cast<double>(p.timestamp_us) * 1e-6, p.x, p.y, p.z,
                             static_cast<double>(p.q[1]), static_cast<double>(p.q[2]), static_cast<double>(p.q[3]), static_cast<double>(p.q[0]));
                std::fflush(tum);
            }
            if (csv != nullptr) {
                std::fprintf(csv, "%llu,%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.9f,%.6f,%.6f,%.6f,%d,%d\n", static_cast<unsigned long long>(p.timestamp_us), p.x, p.y, p.z,
                             static_cast<double>(p.q[0]), static_cast<double>(p.q[1]), static_cast<double>(p.q[2]), static_cast<double>(p.q[3]), p.vx, p.vy, p.vz, snap.features, snap.health);
                std::fflush(csv);
            }
        }

        if (show_view && !view.render(runtime.stats(), poses, last_features, last_health, runtime.publishable())) {
            g_stop.store(true);
            break;
        }

        const uint64_t now_ns = static_cast<uint64_t>(steadyNowNs());
        if (last_report_ns == 0 || now_ns - last_report_ns >= 1000000000ULL) {
            last_report_ns = now_ns;
            const auto st = runtime.stats();
            const bool tty = ::isatty(STDOUT_FILENO) != 0;
            const char* c_reset = tty ? "\033[0m" : "";
            const char* c_tag = tty ? "\033[1;36m" : "";
            const char* c_dim = tty ? "\033[2m" : "";
            const char* c_pos = tty ? "\033[1;33m" : "";
            const char* c_vel = tty ? "\033[36m" : "";
            const char* c_feat = tty ? (last_features < 20 ? "\033[1;31m" : (last_features < 40 ? "\033[33m" : "\033[32m")) : "";
            const bool ok = runtime.publishable();
            const char* c_state = tty ? (ok ? "\033[1;32m" : "\033[1;33m") : "";
            const char* state = ok ? "OK" : "等待初始化/时间基";
            if (has_last_pose) {
                const double qw = last_pose.q[0], qx = last_pose.q[1], qy = last_pose.q[2], qz = last_pose.q[3];
                const double yaw_deg = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)) * (180.0 / 3.14159265358979323846);
                const double speed = std::sqrt(static_cast<double>(last_pose.vx) * last_pose.vx + static_cast<double>(last_pose.vy) * last_pose.vy +
                                               static_cast<double>(last_pose.vz) * last_pose.vz);
                std::printf("%s[bench]%s %s位姿=%llu 帧=%llu 丢=%llu imu=%.1fHz%s %sfeat=%d%s %spos=(%+.2f,%+.2f,%+.2f)m%s %svel=(%+.2f,%+.2f,%+.2f) |v|=%.2fm/s yaw=%+.1f°%s %s%s%s\n",
                            c_tag, c_reset, c_dim, static_cast<unsigned long long>(poses), static_cast<unsigned long long>(st.frames_fed),
                            static_cast<unsigned long long>(st.frames_dropped), st.imu_hz, c_reset, c_feat, last_features, c_reset, c_pos,
                            last_pose.x, last_pose.y, last_pose.z, c_reset, c_vel, last_pose.vx, last_pose.vy, last_pose.vz, speed, yaw_deg, c_reset,
                            c_state, state, c_reset);
            } else {
                std::printf("%s[bench]%s %s位姿=%llu 帧=%llu 丢=%llu imu=%.1fHz%s %sfeat=%d%s %s%s%s\n", c_tag, c_reset, c_dim,
                            static_cast<unsigned long long>(poses), static_cast<unsigned long long>(st.frames_fed),
                            static_cast<unsigned long long>(st.frames_dropped), st.imu_hz, c_reset, c_feat, last_features, c_reset, c_state, state,
                            c_reset);
            }
            std::fflush(stdout);
        }

        if (replay && replay->finished()) {
            break;
        }
        if (opt.duration_s > 0.0) {
            const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start_time;
            if (elapsed.count() >= opt.duration_s) {
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(show_view ? 15 : 20));
    }

    view.close();

    runtime.stop();
    if (recorder) {
        recorder->close();
        std::printf("[bench] 录制结束，队列丢帧=%llu 写失败=%llu\n", static_cast<unsigned long long>(recorder->dropped()),
                    static_cast<unsigned long long>(recorder->writeFailures()));
    }
    if (tee) tee.reset();
    if (opt.replay_dir.empty()) {
        shm_camera.stop();
        camera_server.stop();
    }
    if (tum != nullptr) std::fclose(tum);
    if (csv != nullptr) std::fclose(csv);
    std::printf("[bench] 结束，共 %llu 个位姿\n", static_cast<unsigned long long>(poses));
    return 0;
}
