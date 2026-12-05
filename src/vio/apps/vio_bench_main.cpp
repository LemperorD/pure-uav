// 台架/电脑直连入口：只吃相机（camera_server 的 V3 通道），完全不依赖飞控。
//
// 与 vio_live 的区别：
//   - 不打开串口、不发 ODOMETRY、不等心跳；也没有飞控 IMU。
//   - 时基用 VioRuntime 的相机时钟路径（帧内 IMU + 曝光中点 → 主机 Unix）。
//   - 复用已经验证过的 VioRuntime / ShmCameraSource / VioEstimator，不复制时间逻辑。
//
// 三种用法：
//   1) 实时（默认自动拉起 camera_server）：
//        ./bin/vio_bench --camera-config config/camera-uvc.yaml
//   2) 实时 + 录制双目/IMU（标定完调参复盘用）：
//        ./bin/vio_bench --camera-config config/camera-uvc.yaml --record out/rec1
//   3) 回放录制数据（不需要相机、不需要 camera_server）：
//        ./bin/vio_bench --replay out/rec1 --camera-config config/camera-uvc.yaml
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>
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
    bool init_vel_zero = true;
    bool online_timeoffset = false;
    double itb_rpy[3] = {0.0, 0.0, 0.0};
};

void usage(const char* argv0) {
    std::printf(
        "用法: %s [选项]\n"
        "  --camera-config FILE  相机配置（默认 config/camera.yaml）\n"
        "  --channel NAME        覆盖 VIO 共享内存名（默认取配置）\n"
        "  --shm-timeout-ms N    等待相机通道就绪的毫秒数\n"
        "  --duration S          运行秒数（0 = 一直跑）\n"
        "  --tum PATH            轨迹输出（TUM）\n"
        "  --csv PATH            位姿 CSV 输出\n"
        "  --record DIR          录制双目灰度 + IMU\n"
        "  --replay DIR          回放录制数据（不打开相机、不启动 camera_server）\n"
        "  --external-camera     使用已运行的 camera_server（默认自动拉起）\n"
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
            out.record_dir = value("--record");
        } else if (arg == "--replay") {
            out.replay_dir = value("--replay");
        } else if (arg == "--external-camera") {
            out.external_camera = true;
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
        std::printf("[bench] 录制中 → %s（cam0/ cam1/ images.csv imu.csv）\n", opt.record_dir.c_str());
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

    const auto start_time = std::chrono::steady_clock::now();
    uint64_t last_pose_us = 0;
    uint64_t last_report_ns = 0;
    uint64_t poses = 0;
    while (!g_stop.load()) {
        pure_uav::VioPoseSnapshot snap;
        if (runtime.latestPose(snap) && snap.valid && snap.pose.timestamp_us != last_pose_us) {
            last_pose_us = snap.pose.timestamp_us;
            ++poses;
            const auto& p = snap.pose;
            if (tum != nullptr) {
                std::fprintf(tum, "%.6f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", static_cast<double>(p.timestamp_us) * 1e-6, p.x, p.y, p.z,
                             static_cast<double>(p.q[1]), static_cast<double>(p.q[2]), static_cast<double>(p.q[3]), static_cast<double>(p.q[0]));
            }
            if (csv != nullptr) {
                std::fprintf(csv, "%llu,%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.9f,%.6f,%.6f,%.6f,%d,%d\n", static_cast<unsigned long long>(p.timestamp_us), p.x, p.y, p.z,
                             static_cast<double>(p.q[0]), static_cast<double>(p.q[1]), static_cast<double>(p.q[2]), static_cast<double>(p.q[3]), p.vx, p.vy, p.vz, snap.features, snap.health);
            }
        }

        const uint64_t now_ns = static_cast<uint64_t>(steadyNowNs());
        if (last_report_ns == 0 || now_ns - last_report_ns >= 1000000000ULL) {
            last_report_ns = now_ns;
            const auto st = runtime.stats();
            std::printf("[bench] 位姿=%llu 帧喂入=%llu 丢帧=%llu imu=%llu imu丢=%llu %.1fHz %s\n", static_cast<unsigned long long>(poses),
                        static_cast<unsigned long long>(st.frames_fed), static_cast<unsigned long long>(st.frames_dropped),
                        static_cast<unsigned long long>(st.imu_popped), static_cast<unsigned long long>(st.imu_dropped), st.imu_hz,
                        runtime.publishable() ? "OK" : "等待初始化/时间基");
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
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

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
