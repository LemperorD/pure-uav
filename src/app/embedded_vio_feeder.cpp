#include "embedded_vio_feeder.hpp"

#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <initializer_list>
#include <stdexcept>
#include <vector>

#include "cpu_affinity.hpp"
#include "live_timing.hpp"

namespace pure_uav::app {
namespace {

using Clock = std::chrono::steady_clock;

int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void checkAllowedKeys(const YAML::Node& node, std::initializer_list<const char*> allowed, const std::string& section) {
    if (!node || !node.IsMap()) {
        return;
    }
    for (const auto& kv : node) {
        const std::string key = kv.first.as<std::string>();
        bool ok = false;
        for (const char* name : allowed) {
            if (key == name) {
                ok = true;
                break;
            }
        }
        if (!ok) {
            throw std::runtime_error("Unknown setting " + section + "." + key);
        }
    }
}

template <typename T>
void readKey(const YAML::Node& node, const char* key, T& out) {
    if (node && node[key]) {
        out = node[key].as<T>();
    }
}

Eigen::Matrix3d rpyDegToMatrix(double roll_deg, double pitch_deg, double yaw_deg) {
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double cr = std::cos(roll_deg * kDegToRad);
    const double sr = std::sin(roll_deg * kDegToRad);
    const double cp = std::cos(pitch_deg * kDegToRad);
    const double sp = std::sin(pitch_deg * kDegToRad);
    const double cy = std::cos(yaw_deg * kDegToRad);
    const double sy = std::sin(yaw_deg * kDegToRad);
    Eigen::Matrix3d R;
    R << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
         sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
         -sp,     cp * sr,                cp * cr;
    return R;
}

}  // namespace

EmbeddedVioFeeder::~EmbeddedVioFeeder() {
    stop();
}

bool EmbeddedVioFeeder::loadConfig(const Config& cfg, std::string& error) {
    try {
        user_cfg_ = cfg;
        resolved_camera_path_ = camera::locateCameraConfig(cfg.camera_config);
        resolved_vio_path_ = findConfigFile(cfg.vio_config);

        std::string cam_err;
        if (!camera::loadCaptureConfig(resolved_camera_path_, capture_, cam_err)) {
            error = cam_err;
            return false;
        }

        const YAML::Node top = YAML::LoadFile(resolved_vio_path_);
        checkAllowedKeys(top, {"vio"}, "root");
        const YAML::Node vio = top["vio"];
        require(vio && vio.IsMap(), "Missing vio mapping in " + resolved_vio_path_);
        checkAllowedKeys(vio, {"use_depth_init", "init_vel_zero", "static_init", "online_timeoffset", "imu_to_body_rpy", "input", "pose"}, "vio");

        vio_opt_ = VioEstimator::Options{};
        vio_opt_.config_dir = capture_.vio_config_dir;
        vio_opt_.verbose = false;
        vio_opt_.quiet_runtime = true;
        readKey(vio, "use_depth_init", vio_opt_.use_depth_init);
        vio_opt_.use_depth_init = capture_.use_depth && vio_opt_.use_depth_init;
        readKey(vio, "init_vel_zero", vio_opt_.init_vel_zero);
        readKey(vio, "static_init", vio_opt_.static_init);
        readKey(vio, "online_timeoffset", vio_opt_.estimate_camera_timeoffset);
        imu_to_body_rpy_deg_ = {0.0, 0.0, 0.0};
        if (vio["imu_to_body_rpy"]) {
            const auto rpy = vio["imu_to_body_rpy"].as<std::vector<double>>();
            require(rpy.size() == 3U, "vio.imu_to_body_rpy must be [roll_deg, pitch_deg, yaw_deg]");
            imu_to_body_rpy_deg_ = {rpy[0], rpy[1], rpy[2]};
            vio_opt_.R_imu_to_body = rpyDegToMatrix(rpy[0], rpy[1], rpy[2]);
        }

        // 命令行覆盖
        if (cfg.static_init.has_value()) {
            vio_opt_.static_init = *cfg.static_init;
        }
        if (cfg.online_timeoffset.has_value()) {
            vio_opt_.estimate_camera_timeoffset = *cfg.online_timeoffset;
        }
        if (cfg.imu_to_body_rpy_deg.has_value()) {
            const auto& rpy = *cfg.imu_to_body_rpy_deg;
            imu_to_body_rpy_deg_ = rpy;
            vio_opt_.R_imu_to_body = rpyDegToMatrix(rpy[0], rpy[1], rpy[2]);
        }

        shm_cfg_ = ShmCameraSource::Config{};
        shm_cfg_.config_dir = capture_.vio_config_dir;
        shm_cfg_.width = capture_.width;
        shm_cfg_.height = capture_.height;
        shm_cfg_.fps = capture_.fps;
        shm_cfg_.use_depth = capture_.use_depth;
        shm_cfg_.timeout_ms = cfg.shm_timeout_ms >= 0 ? cfg.shm_timeout_ms : capture_.ready_timeout_ms;
        shm_cfg_.channel = camera::kVioChannel;

        const YAML::Node input = vio["input"];
        checkAllowedKeys(input, {"shm_vio", "shm_vio_right"}, "vio.input");
        readKey(input, "shm_vio", shm_cfg_.channel);
        readKey(input, "shm_vio_right", shm_cfg_.right_channel);
        if (!cfg.shm_vio.empty()) {
            shm_cfg_.channel = cfg.shm_vio;
        }
        require(shm_cfg_.channel.size() > 1 && shm_cfg_.channel.front() == '/' && shm_cfg_.channel.find('/', 1) == std::string::npos,
                "vio.input.shm_vio must be a POSIX shared memory name such as /pure_uav_camera_vio");

        pub_policy_ = VioPublicationPolicy{};
        max_age_ms_ = 150;
        const YAML::Node pose = vio["pose"];
        checkAllowedKeys(pose, {"max_age_ms", "quality_ok", "quality_degraded", "pos_sigma_ok_m", "vel_sigma_ok_mps", "pos_sigma_degraded_m", "vel_sigma_degraded_mps"}, "vio.pose");
        readKey(pose, "max_age_ms", max_age_ms_);
        readKey(pose, "quality_ok", pub_policy_.quality_ok);
        readKey(pose, "quality_degraded", pub_policy_.quality_degraded);
        readKey(pose, "pos_sigma_ok_m", pub_policy_.pos_sigma_ok_m);
        readKey(pose, "vel_sigma_ok_mps", pub_policy_.vel_sigma_ok_mps);
        readKey(pose, "pos_sigma_degraded_m", pub_policy_.pos_sigma_degraded_m);
        readKey(pose, "vel_sigma_degraded_mps", pub_policy_.vel_sigma_degraded_mps);
        require(max_age_ms_ >= 1 && max_age_ms_ <= 2000, "vio.pose.max_age_ms out of range [1, 2000]");

        config_loaded_ = true;
        error.clear();
        return true;
    } catch (const std::exception& e) {
        error = e.what();
        return false;
    }
}

void EmbeddedVioFeeder::printConfig() const {
    std::printf(
        "  camera_config : %s (%dx%d@%d depth=%d)\n"
        "  vio_config    : %s\n"
        "  vio_calib_dir : %s\n"
        "  vio_options   : static_init=%s online_timeoffset=%s init_vel_zero=%s send_odometry=%s imu_to_body_rpy=[%.2f,%.2f,%.2f]\n"
        "  vio_shm       : %s (timeout=%d ms, external_camera=%s)\n",
        resolved_camera_path_.c_str(), capture_.width, capture_.height, capture_.fps, capture_.use_depth ? 1 : 0,
        resolved_vio_path_.c_str(), vio_opt_.config_dir.c_str(),
        vio_opt_.static_init ? "true" : "false", vio_opt_.estimate_camera_timeoffset ? "true" : "false",
        vio_opt_.init_vel_zero ? "true" : "false", user_cfg_.send_odometry ? "true" : "false",
        imu_to_body_rpy_deg_[0], imu_to_body_rpy_deg_[1], imu_to_body_rpy_deg_[2],
        shm_cfg_.channel.c_str(), shm_cfg_.timeout_ms, user_cfg_.external_camera ? "true" : "false");
}

bool EmbeddedVioFeeder::start(Communicator& comm, const std::atomic<bool>& startup_stop, std::string& error) {
    if (!config_loaded_) {
        error = "EmbeddedVioFeeder::loadConfig() must be called before start()";
        return false;
    }
    stop();
    comm_ = &comm;
    stop_flag_.store(false);

    // 1. 启动托管 camera_server（子进程会自行读取 PURE_CAM_CPUS 绑核）
    ShmCameraSource::Config runtime_shm_cfg = shm_cfg_;
    if (!user_cfg_.external_camera) {
        if (!camera_server_.start(resolved_camera_path_, runtime_shm_cfg.channel, runtime_shm_cfg.timeout_ms, startup_stop, error)) {
            return false;
        }
        runtime_shm_cfg.timeout_ms = 0;
    }
    if (startup_stop.load()) {
        camera_server_.stop();
        error = "启动阶段收到中断";
        return false;
    }

    // 2. 绑定本进程 VIO 核簇（camera_server 已 fork 完成，避免影响其子进程核簇）
    applyCpuAffinityFromEnv("PURE_VIO_CPUS", "test_drone_vio");

    // 3. 打开共享内存相机通道
    if (!camera_.start(runtime_shm_cfg, &error)) {
        camera_server_.stop();
        return false;
    }
    const auto stream = camera_.streamMeta();
    camera_imu_.store(camera_.cameraImu());
    std::printf("[VIO] 相机通道已连接: %ux%u@%u stereo=%u imu=%u（IMU源=%s）\n",
                stream.width, stream.height, stream.fps, stream.has_stereo, stream.has_imu,
                camera_imu_.load() ? "相机内置IMU" : "飞控MAVLink");
    std::fflush(stdout);

    // 4. 可选位姿轨迹落盘（与 analyze_live.py 格式兼容）
    if (!user_cfg_.out_dir.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(user_cfg_.out_dir, ec);
        if (!all_logger_.open(user_cfg_.out_dir + "/pose.csv", user_cfg_.out_dir + "/traj.tum")) {
            std::fprintf(stderr, "[VIO][WARN] 无法打开位姿输出文件：%s\n", user_cfg_.out_dir.c_str());
        }
        if (!safe_logger_.open("", user_cfg_.out_dir + "/traj_safe.tum")) {
            std::fprintf(stderr, "[VIO][WARN] 无法打开安全轨迹文件：%s/traj_safe.tum\n", user_cfg_.out_dir.c_str());
        }
    }

    // 5. 启动 VioRuntime（内部线程吃双目+内嵌 IMU，自动按 comm.isArmed() 切 ZUPT）
    imu_source_ = std::make_unique<CommImuSource>(comm);
    vio_ = std::make_unique<VioRuntime>(vio_opt_, *imu_source_, camera_, pub_policy_);
    if (!vio_->start(&error)) {
        vio_.reset();
        imu_source_.reset();
        all_logger_.close();
        safe_logger_.close();
        camera_.stop();
        camera_server_.stop();
        return false;
    }

    // 6. 启动 50 Hz 门控与 ODOMETRY 推送线程
    running_.store(true);
    pub_thread_ = std::thread([this] { publisherLoop(); });
    return true;
}

void EmbeddedVioFeeder::publisherLoop() {
    uint64_t last_sent_us = 0;
    uint64_t last_logged_us = 0;
    uint64_t cur_session = 0;
    uint64_t cur_generation = 0;
    uint64_t sent = 0;
    uint64_t send_errors = 0;
    uint64_t would_send = 0;
    std::array<uint64_t, static_cast<size_t>(PoseGateReason::count)> blocked{};

    auto next_tick = Clock::now();
    auto last_log = next_tick;
    uint64_t last_log_sent = 0;
    uint64_t last_log_frames = 0;
    bool was_sending = false;
    constexpr auto kPeriod = std::chrono::milliseconds(20);  // 50 Hz 轮询，仅在新位姿到达时发一次

    while (!stop_flag_.load(std::memory_order_relaxed)) {
        const bool vio_ok = vio_ && vio_->running();
        const bool cam_ok = camera_.running();
        if (!vio_ok) {
            running_.store(false);
            const auto stats = vio_ ? vio_->stats() : VioRuntime::Stats{};
            {
                std::lock_guard<std::mutex> lk(status_mtx_);
                latest_status_.running = false;
                latest_status_.camera_running = cam_ok;
                latest_status_.last_error = stats.last_error.empty() ? "VIO 工作线程已退出" : stats.last_error;
            }
            std::fprintf(stderr, "[VIO][ERROR] VIO 工作线程已停止：%s\n", stats.last_error.empty() ? "-" : stats.last_error.c_str());
            break;
        }

        VioPoseSnapshot snap_copy;
        bool pub_ready = false;
        bool sent_now = false;
        PoseGateReason last_reason = PoseGateReason::invalid;

        {
            auto guard = vio_->publication();
            const auto& snapshot = guard.snapshot();
            snap_copy = snapshot;
            pub_ready = guard.publishable();

            const uint64_t session = comm_->reconnectCount();
            const uint64_t generation = guard.generation();
            if (session != cur_session || generation != cur_generation) {
                cur_session = session;
                cur_generation = generation;
                last_sent_us = 0;
            }

            if (snapshot.pose.timestamp_us > 0 && snapshot.pose.timestamp_us != last_logged_us) {
                last_logged_us = snapshot.pose.timestamp_us;
                if (all_logger_.isOpen()) {
                    all_logger_.log(snapshot.pose);
                }
            }

            PoseGateContext gate;
            gate.last_sent_us = last_sent_us;
            gate.publishable = pub_ready;
            gate.clock_valid = guard.clockValid();
            gate.timebase_generation = cur_generation;
            gate.connected = comm_->isConnected();
            gate.session = cur_session;
            gate.now_ns = steadyNowNs();
            gate.max_age_ms = max_age_ms_;

            last_reason = poseGateReason(snapshot, gate);
            if (last_reason == PoseGateReason::allow) {
                if (!user_cfg_.send_odometry) {
                    ++would_send;
                    last_sent_us = snapshot.pose.timestamp_us;
                } else {
                    VisionPose pose = snapshot.pose;
                    pose.quality = static_cast<int8_t>(snapshot.quality);
                    pose.reset_counter = odometryResetCounter(static_cast<uint64_t>(snapshot.rebuilds));
                    pose.pos_sigma_m = snapshot.pos_sigma_m;
                    pose.vel_sigma_mps = snapshot.vel_sigma_mps;
                    if (comm_->pushVisionPoseForSession(pose, cur_session)) {
                        last_sent_us = pose.timestamp_us;
                        ++sent;
                        sent_now = true;
                        if (safe_logger_.isOpen()) {
                            safe_logger_.log(pose);
                        }
                    } else {
                        ++send_errors;
                    }
                }
            } else {
                ++blocked[static_cast<size_t>(last_reason)];
            }
        }

        if (sent_now && !was_sending) {
            was_sending = true;
            std::printf("[VIO] ✅ 已开始向飞控发送 ODOMETRY（健康 %s，特征 %d）\n",
                        toString(static_cast<VioHealthState>(snap_copy.health)), snap_copy.features);
            std::fflush(stdout);
        } else if (was_sending && !pub_ready && last_reason == PoseGateReason::lost) {
            was_sending = false;
            std::printf("[VIO] ⛔ 视觉失效（%s，特征 %d）→ 暂停发送 ODOMETRY\n",
                        toString(static_cast<VioHealthState>(snap_copy.health)), snap_copy.features);
            std::fflush(stdout);
        }

        const auto stats = vio_->stats();
        const int64_t now_ns = steadyNowNs();
        const double capture_age_ms = snap_copy.sample_host_ns > 0 ? static_cast<double>(now_ns - snap_copy.sample_host_ns) * 1e-6 : -1.0;
        const uint64_t non_dup_blocked = blocked[static_cast<size_t>(PoseGateReason::stale)] +
                                         blocked[static_cast<size_t>(PoseGateReason::lost)] +
                                         blocked[static_cast<size_t>(PoseGateReason::timebase)] +
                                         blocked[static_cast<size_t>(PoseGateReason::session)] +
                                         blocked[static_cast<size_t>(PoseGateReason::disconnected)];
        {
            std::lock_guard<std::mutex> lk(status_mtx_);
            latest_status_.running = true;
            latest_status_.camera_running = cam_ok;
            latest_status_.camera_imu = camera_imu_.load();
            latest_status_.initialized = snap_copy.pose.timestamp_us > 0;
            latest_status_.publishable = pub_ready;
            latest_status_.health = snap_copy.health;
            latest_status_.features = snap_copy.features;
            latest_status_.sent = sent;
            latest_status_.send_errors = send_errors;
            latest_status_.would_send = would_send;
            latest_status_.blocked = non_dup_blocked;
            latest_status_.frames_fed = stats.frames_fed;
            latest_status_.poses = stats.poses;
            latest_status_.imu_hz = stats.imu_hz;
            latest_status_.capture_age_ms = capture_age_ms;
            latest_status_.x = snap_copy.pose.x;
            latest_status_.y = snap_copy.pose.y;
            latest_status_.z = snap_copy.pose.z;
            latest_status_.last_error = stats.last_error;
            total_blocked_ = non_dup_blocked;
        }

        const auto now = Clock::now();
        if (now - last_log >= std::chrono::duration<double>(user_cfg_.status_period_s)) {
            const double dt_s = std::chrono::duration<double>(now - last_log).count();
            last_log = now;
            const uint64_t total_frames = stats.frames_fed + stats.frames_dropped;
            const double out_hz = dt_s > 0.0 ? static_cast<double>(sent - last_log_sent) / dt_s : 0.0;
            const double cam_hz = dt_s > 0.0 ? static_cast<double>(total_frames - last_log_frames) / dt_s : 0.0;
            last_log_sent = sent;
            last_log_frames = total_frames;

            EstimatorStatus est;
            const bool est_ok = comm_->getEstimatorStatus(est, 1000);
            char pos_buf[64];
            char vel_buf[64];
            if (snap_copy.pose.timestamp_us > 0) {
                std::snprintf(pos_buf, sizeof(pos_buf), "(%+.2f,%+.2f,%+.2f)m", snap_copy.pose.x, snap_copy.pose.y, snap_copy.pose.z);
                std::snprintf(vel_buf, sizeof(vel_buf), "(%+.2f,%+.2f,%+.2f)m/s", snap_copy.pose.vx, snap_copy.pose.vy, snap_copy.pose.vz);
            } else {
                std::snprintf(pos_buf, sizeof(pos_buf), "(-,-,-)m");
                std::snprintf(vel_buf, sizeof(vel_buf), "(-,-,-)m/s");
            }
            std::printf("[VIO] 位置=%s 速度=%s 发飞控=%.1fHz IMU=%.1fHz Cam=%.1fHz | health=%s feat=%d sent=%llu err=%llu blk=%llu age=%.1fms ekf_flags=%d\n",
                        pos_buf, vel_buf, out_hz, stats.imu_hz, cam_hz,
                        toString(static_cast<VioHealthState>(snap_copy.health)), snap_copy.features,
                        static_cast<unsigned long long>(sent), static_cast<unsigned long long>(send_errors),
                        static_cast<unsigned long long>(non_dup_blocked), capture_age_ms,
                        est_ok ? static_cast<int>(est.flags) : -1);
            std::fflush(stdout);
        }

        next_tick += kPeriod;
        const auto after = Clock::now();
        if (next_tick <= after) {
            next_tick = after + kPeriod;
        }
        std::this_thread::sleep_until(next_tick);
    }
    running_.store(false);
}

void EmbeddedVioFeeder::stop() {
    stop_flag_.store(true);
    if (pub_thread_.joinable()) {
        pub_thread_.join();
    }
    if (vio_) {
        vio_->stop();
        vio_.reset();
    }
    camera_.stop();
    camera_server_.stop();
    imu_source_.reset();
    all_logger_.close();
    safe_logger_.close();
    running_.store(false);
}

bool EmbeddedVioFeeder::cameraImu() const noexcept {
    return camera_imu_.load();
}

bool EmbeddedVioFeeder::staticInitEnabled() const noexcept {
    return vio_opt_.static_init;
}

std::string EmbeddedVioFeeder::outDir() const {
    return user_cfg_.out_dir;
}

EmbeddedVioFeeder::Status EmbeddedVioFeeder::status() const {
    std::lock_guard<std::mutex> lk(status_mtx_);
    return latest_status_;
}

}  // namespace pure_uav::app
