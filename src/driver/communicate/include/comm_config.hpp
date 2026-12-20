#pragma once

#include <cstdint>
#include <string>

namespace pure_uav {

// 通信模块配置
struct CommConfig {
    std::string device = "/dev/ttyACM0";
    int baudrate = 921600;
    int heartbeat_timeout_ms = 2000;  // 心跳超时判定掉线（毫秒）
    // 消息流下发间隔（微秒）
    int attitude_interval_us = 20000;        // 姿态 50Hz
    int local_position_interval_us = 20000;  // 位置+速度 50Hz
    // ALTITUDE 10Hz：只取 PX4 EKF2 融合的 altitude_local（局部高度，上正下负），供 test_drone 定高。
    int altitude_interval_us = 100000;
    int highres_imu_interval_us = 10000;     // IMU 100Hz
    int battery_interval_us = 1000000;       // 电量 1Hz
    int system_time_interval_us = 1000000;   // 时间同步 1Hz
    // 【2026-12-11】EKF 收敛标志（ESTIMATOR_STATUS）5Hz：起飞预检与地面参考锁定要用，
    // 判断"位置是否有效"，不追求高频。
    int estimator_status_interval_us = 200000;
    // 全局位置（GLOBAL_POSITION_INT）上报间隔，微秒。3 Hz 足够判断"有没有全局位置"。
    int global_position_interval_us = 333333;
    // 【2026-10-29】目标飞控身份。0 = 自动锁定（首个"像飞控"的心跳）。
    // 锁定后只接受该 sysid/compid 的心跳与数据；地面站/机载计算机/其他飞行器一律忽略。
    uint8_t fcu_sysid = 0;
    uint8_t fcu_compid = 0;  // 0 = 不限定组件号
    // 下视测距的直连通道端口（0 = 关闭，只用 MAVLink 的 DISTANCE_SENSOR）。
    //
    // 为什么需要它：实测 PX4 回发的 DISTANCE_SENSOR 与 gz 侧原始读数对不上——
    // 20261207_160412 机体已在板心正上方、gz 报 0.042 m，而 main 收到的是 1.19 m，
    // 且全程不随高度变化（154621 那轮却又是平滑跟随的 1.51→0.45）。
    // 说明 PX4 把它当 rangefinder 吃进 EKF 后回发的是融合量，不是原始测距。
    // 低空定高必须拿到未经滤波的原始值，所以再开一路 UDP 直收 gz 的读数。
    // 直连一旦收到过报文，MAVLink 那一路即停用，避免两个源交替覆盖。
    int distance_udp_port = 0;
};

// 从 YAML 加载通信配置
bool loadCommConfig(const std::string& yaml_path, CommConfig& cfg);

// 自动查找配置文件：先试相对路径（当前目录），再从可执行文件位置逐层往上找
std::string findConfigFile(const std::string& rel_path = "config/driver.yaml");

inline bool validHighresImuInterval(int interval_us) {
    return interval_us >= 1000 && interval_us <= 47619;
}

}  // namespace pure_uav
