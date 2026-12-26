#pragma once
// 单进程内嵌 VIO 推送器：供 test_drone_vio 与飞控飞行控制共用同一条串口（Communicator）。
// 职责：
//   1) 托管启停 camera_server（或连接 --external-camera）并打开 ShmCameraSource（AR0234 双目 + 内嵌 IMU）；
//   2) 运行 VioRuntime（自动随 comm.isArmed() 切换 ZUPT）；
//   3) 在独立 50 Hz 线程里做 PoseGate 门控，通过同一个 Communicator 发送 MAVLink ODOMETRY；
//   4) 同步把 pose.csv / traj.tum / traj_safe.tum 写入输出目录，方便跑完用 analyze_live.py 分析。
// 生命周期与中断解耦：飞行中按 Ctrl-C 触发 safeAbort 降落/交接期间，本推送器继续给飞控喂 ODOMETRY，
// 直到飞行流程完全结束后由宿主显式 stop()。

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "camera_config.hpp"
#include "camera_server_process.hpp"
#include "communicator.hpp"
#include "glue/comm_imu_source.hpp"
#include "pose_gate.hpp"
#include "pure_uav/pose_logger.hpp"
#include "pure_uav/vio_runtime.hpp"
#include "shm_camera_source.hpp"

namespace pure_uav::app {

class EmbeddedVioFeeder {
  public:
    struct Config {
        std::string camera_config = "config/camera.yaml";
        std::string vio_config = "config/vio.yaml";
        std::string shm_vio;  // 空则取 vio.yaml 的 vio.input.shm_vio
        int shm_timeout_ms = -1;
        bool external_camera = false;
        std::optional<bool> static_init;
        std::optional<bool> online_timeoffset;
        std::optional<std::array<double, 3>> imu_to_body_rpy_deg;
        bool send_odometry = true;
        std::string out_dir;  // 非空则写 pose.csv / traj.tum / traj_safe.tum
        double status_period_s = 2.0;
    };

    struct Status {
        bool running = false;
        bool camera_running = false;
        bool camera_imu = false;
        bool initialized = false;
        bool publishable = false;
        int health = static_cast<int>(VioHealthState::UNKNOWN);
        int features = 0;
        uint64_t sent = 0;
        uint64_t send_errors = 0;
        uint64_t would_send = 0;
        uint64_t blocked = 0;
        uint64_t frames_fed = 0;
        uint64_t poses = 0;
        double imu_hz = 0.0;
        double capture_age_ms = -1.0;
        float x = 0.0F;
        float y = 0.0F;
        float z = 0.0F;
        std::string last_error;
    };

    EmbeddedVioFeeder() = default;
    ~EmbeddedVioFeeder();

    EmbeddedVioFeeder(const EmbeddedVioFeeder&) = delete;
    EmbeddedVioFeeder& operator=(const EmbeddedVioFeeder&) = delete;

    /// 加载并校验 camera.yaml + vio.yaml（不打开硬件，供 --check-config 与启动前校验共用）。
    bool loadConfig(const Config& cfg, std::string& error);
    void printConfig() const;

    /// 启动 camera_server、ShmCameraSource、VioRuntime 与 50 Hz ODOMETRY 推送线程。
    /// startup_stop 仅用于中断启动等待（例如等 camera_server 就绪时按 Ctrl-C）。
    bool start(Communicator& comm, const std::atomic<bool>& startup_stop, std::string& error);

    /// 停止推送线程、VioRuntime、相机连接与托管 camera_server，并关闭轨迹文件。可重复调用。
    void stop();

    [[nodiscard]] bool cameraImu() const noexcept;
    [[nodiscard]] bool staticInitEnabled() const noexcept;
    [[nodiscard]] std::string outDir() const;
    [[nodiscard]] Status status() const;

  private:
    void publisherLoop();

    Config user_cfg_;
    std::string resolved_camera_path_;
    std::string resolved_vio_path_;
    camera::CaptureConfig capture_;
    VioEstimator::Options vio_opt_;
    std::array<double, 3> imu_to_body_rpy_deg_{0.0, 0.0, 0.0};
    VioPublicationPolicy pub_policy_;
    ShmCameraSource::Config shm_cfg_;
    int max_age_ms_ = 150;
    bool config_loaded_ = false;

    Communicator* comm_ = nullptr;
    std::unique_ptr<CommImuSource> imu_source_;
    camera::CameraServerProcess camera_server_;
    ShmCameraSource camera_;
    std::unique_ptr<VioRuntime> vio_;
    PoseLogger all_logger_;
    PoseLogger safe_logger_;

    std::atomic<bool> stop_flag_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> camera_imu_{false};
    std::thread pub_thread_;

    mutable std::mutex status_mtx_;
    Status latest_status_;
    uint64_t total_blocked_ = 0;
};

}  // namespace pure_uav::app
