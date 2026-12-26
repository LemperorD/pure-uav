#pragma once
// 供 test_drone_vio 复用的 test_drone 飞行状态机接口；
// 单独构建 bin/test_drone 时不启用此接口，也不引入任何 VIO/相机依赖。

#include <string>

#include "communicator.hpp"

namespace pure_uav::test_drone_app {

struct FlightOptions {
    std::string config = "config/test_drone.yaml";
    bool self_takeoff = false;
    bool no_pos = false;
    bool ignore_battery = false;
    bool skip_system_time_check = false;  // 相机内置 IMU（如 AR0234）不依赖 PX4 SYSTEM_TIME
    float climb_out_x = 0.0F;
    float climb_out_y = 0.0F;
};

/// 校验 test_drone.yaml 配置（不打开串口/日志），同时返回 link.timeout_s 等供外层使用。
bool validateTestDroneConfigFile(const std::string& config_path, int& out_link_timeout_s, int& out_estimator_max_age_ms, std::string& resolved_path, std::string& error);

/// 供外层在进入飞行状态机前安装并查询与 test_drone 共用的中断标志（Ctrl-C / SIGTERM）。
void installSignalHandlers();
bool isInterrupted();
void requestStop();

/// 在已经打开的 Communicator 上执行完整的 test_drone 飞行流程：
///   waitLink（复核遥测，不重新打开串口）→ preflight → ground_ref → arm → takeoff/climb
///   → offboard hover → land → disarm（或 safeAbort）。
/// 返回前不调用 comm.stop()，由调用方在停止背景 VIO 后统一关闭串口。
int runFlightWithOpenLink(Communicator& comm, const FlightOptions& options);

}  // namespace pure_uav::test_drone_app
