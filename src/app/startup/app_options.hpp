#pragma once

#include <optional>
#include <string>
#include <vector>

namespace pure_uav::app {

struct AppOptions {
    bool help = false;
    bool no_send = false;
    // 仅关闭发给 PX4 的 VIO ODOMETRY，任务指令仍正常发送；仿真里让 PX4 用
    // Gazebo/GPS 自身位置，避免 VIO 漂移污染 EKF。
    bool no_vio_odometry = false;
    // 仿真折中：只把 VIO 的姿态/yaw 给 PX4，位置和速度发 NaN，避免 VIO 漂移
    // 污染 EKF 位置；PX4 位置仍由 Gazebo GPS 提供。
    bool vio_yaw_only = false;
    bool check_config = false;
    bool no_detection = false;
    bool external_camera = false;
    bool mission = false;
    // 真机起飞兼容：跳过电量百分比检查（仍校验电压有效）；覆盖静止/动态初始化与彩色推流帧率。
    std::optional<bool> ignore_battery;
    std::optional<bool> static_init;
    int color_max_hz = -1;
    std::string serial_override;
    int baud_override = 0;
    std::string mission_config = "config/mission.yaml";
    // 仿真撞击事件文件：内容为 epoch 毫秒；为空表示不启用。
    std::string strike_contact_file;
    std::string detect_bin, detection_config;
    std::vector<std::string> detect_args;
    std::string config = "config/app.yaml";
    std::string camera_config = "config/camera.yaml";
    std::string driver_config_path, vio_config_path, shm_vio;
    int shm_timeout_ms = -1;
    std::string guidance = "config/onboard-guidance.yaml";
    std::string camera_calibration = "config/guidance-camera.yaml";
    std::string preflight_config = "config/preflight.yaml";
    std::string blackbox;  // 预留：黑匣子尚未接入
};

// 仅解析参数，不打开设备；非法参数抛出 std::invalid_argument。
AppOptions parseAppOptions(int argc, char** argv);
void printAppUsage(const char* name);

}  // namespace pure_uav::app
