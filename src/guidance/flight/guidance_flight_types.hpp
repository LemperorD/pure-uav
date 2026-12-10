#pragma once
// =============================================================================
//  guidance_flight_types.hpp —— 飞行外壳的类型 / 契约 / 配置
//
//  本文件是 guidance/flight 的叶子头：不 include 任何 app/ 文件。
//  数据源/出口的具体实现只在此声明；真机胶水放 src/app/glue/，不把 driver 拖进来。
//  命名空间：pure_uav::guidance::flight。
// =============================================================================

#include <cmath>
#include <cstdint>

#include "guidance_types.hpp"  // PureGuidanceMode / GuidanceParams
#include "vec3.hpp"            // pure_uav::Vec3

namespace pure_uav::guidance::flight {

// ============================================================================
//  §1  采样
// ============================================================================

// 飞控惯导一帧（对应通信模块的 LocalPosition + Attitude）
struct GuidanceInsSample {
    std::uint64_t boot_us = 0;           // 采样时刻（飞控 boot 时钟，µs）
    Vec3 p;                              // 位置（m，外部 NED 口径）
    Vec3 v;                              // 速度（m/s，外部 NED 口径）
    double q[4] = {1.0, 0.0, 0.0, 0.0};  // 姿态 [w,x,y,z]（机体→世界）
    bool has_position = false;
    bool has_attitude = false;
    // 下视测距（机体正下方到反射面的原始距离）。
    // 低空时 EKF 的 z 会被旋翼下洗抬高的气压读数带偏约 0.30 m，
    // 这一段只能靠测距做高度基准；贴板时相机/VIO 同时失效，测距是唯一可靠的垂直观测量。
    bool has_range = false;
    double range_down_m = 0.0;
};

// 检测/视觉一帧（目标方向以像素给出；像素→视线由主循环完成）
struct GuidanceTargetSample {
    std::uint64_t boot_us = 0;  // 曝光时刻（飞控 boot 时钟，µs）
    double u_px = 0.0;          // 检测框中心 x（像素）
    double v_px = 0.0;          // 检测框中心 y（像素）
    bool has_box = false;       // 是否带框
    double w_px = 0.0;          // 框宽（像素）
    double h_px = 0.0;          // 框高（像素）
    double conf = 0.0;          // 置信度 0~1
    int class_id = -1;          // 类别（-1 = 未给）
    bool present = false;       // 本帧是否真的看到目标
    bool has_range = false;     // 是否测得距离
    double range_m = 0.0;       // 距离（m）
    bool has_v_T = false;       // 目标速度（仅仿真真值有）
    Vec3 v_T;                   // 目标速度（外部 NED）
};

// ============================================================================
//  §2  输出与状态
// ============================================================================

enum class GuidanceInputHealth : std::uint8_t {
    kOk = 0,
    kNotFinite,
    kLosZero,
    kLosNotUnit,
    kQuatNotUnit,
    kRangeNegative,
    kStale,
    kTimeBackwards,
    kTimeUnknown,  // 时间基不可用（boot_us == 0）
    kNoRange,      // 无距离输入（未测量到相对距离）
    kNoAttitude,   // 无姿态输入（未测量到当前姿态）
};

enum class GuidanceControlMode : std::uint8_t {
    kAcceleration = 0,  // 发加速度（a_cmd_ned 有效）
    kVelocity = 1,      // 发速度（v_cmd_ned 有效；零速度 = 悬停）
};

struct GuidanceOutput {
    std::uint64_t boot_us = 0;  // 对应采样时刻（飞控 boot µs）
    GuidanceControlMode ctrl = GuidanceControlMode::kAcceleration;
    Vec3 a_cmd_ned;                                    // 期望加速度（NED，m/s²）
    Vec3 v_cmd_ned;                                    // 期望速度（NED，m/s）
    bool hold_yaw = true;                              // 意图标记（通信侧已忽略 yaw）
    double a_cmd_norm = 0.0;                           // 限幅后模长
    bool sat = false;                                  // 是否撞 a_max
    PureGuidanceMode mode = PureGuidanceMode::SEARCH;  // 导引律层面
    bool valid = false;                                // 本拍输入是否可用于制导
    double t_go = 0.0;
    double Vc = 0.0;
    double R = 0.0;
    double lam_dot = 0.0;
    // 本拍视线单位矢量（NED）。无效拍为零矢量；只给日志/诊断用，不参与制导。
    // 有了它，日志器可以用相邻两拍的 û 差分还原 ω 矢量与未滤波模长（见 guidance_flight_log.hpp）。
    Vec3 los_hat_ned;
    GuidanceInputHealth health = GuidanceInputHealth::kOk;
};

enum class GuidanceLoopStatus : std::uint8_t {
    kOk = 0,
    kNotInitialized,
    kStopped,
    kSensorTimeout,
    kUnhealthyInput,
    kSinkError,
    kEstimatorReset,  // 预留：估计器重置监控
};

// ============================================================================
//  §3  端口（拉模型）
// ============================================================================

/// 飞控/仿真惯导数据源（拉模型）。
class GuidanceInsSource {
  public:
    virtual ~GuidanceInsSource() = default;
    /// @brief 取最近一帧惯导。
    /// @param[out] out 仅在返回 true 时写入。
    /// @return 有新帧为 true；false 表示沿用上一帧。
    /// @note 非阻塞、零分配、可每拍调用。
    virtual bool poll(GuidanceInsSample& out) = 0;
    /// @return 数据源是否仍可用。
    [[nodiscard]] virtual bool alive() const = 0;
};

/// 视觉/检测/仿真目标数据源（拉模型）。
class GuidanceTargetSource {
  public:
    virtual ~GuidanceTargetSource() = default;
    /// @brief 取最近一帧目标（像素 + 距离 + 时间戳）。
    /// @param[out] out 仅在返回 true 时写入。
    /// @return 有新帧为 true；false 表示沿用上一帧。
    virtual bool poll(GuidanceTargetSample& out) = 0;
    /// @return 数据源是否仍可用。
    [[nodiscard]] virtual bool alive() const = 0;
};

/// 指令出口（MAVLink / ROS2 / 仿真）。
class GuidanceCommandSink {
  public:
    virtual ~GuidanceCommandSink() = default;
    /// @brief 发送一条指令。
    /// @param out 本拍输出（NED 加速度或速度）。
    /// @return 发送成功为 true。
    virtual bool send(const GuidanceOutput& out) = 0;
    /// @return 出口是否仍可用。
    [[nodiscard]] virtual bool alive() const = 0;
};

/// 空出口：调试“只看算得对不对、不发指令”时用。
class GuidanceNullSink final : public GuidanceCommandSink {
  public:
    bool send(const GuidanceOutput& /*out*/) override {
        return true;
    }
    [[nodiscard]] bool alive() const override {
        return true;
    }
};

// ============================================================================
//  §4  配置
// ============================================================================

struct GuidanceCameraModel {
    double fx = 0.0, fy = 0.0;
    double cx = 0.0, cy = 0.0;
    // 外参：相机系 → 机体系（行主序 9 个 double）
    double R_body_cam[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    int width = 0, height = 0;  // 0 表示旧仿真未指定图像边界
    double distortion[5] = {};  // 原始彩色像素，radtan: k1,k2,p1,p2,k3
    [[nodiscard]] bool valid() const {
        if (!std::isfinite(fx) || !std::isfinite(fy) || fx <= 0 || fy <= 0 || !std::isfinite(cx) || !std::isfinite(cy)) {
            return false;
        }
        for (double d : distortion) {
            if (!std::isfinite(d)) {
                return false;
            }
        }
        return width >= 0 && height >= 0;
    }
    // 逆 Brown 投影；固定迭代、零分配，不把 OpenCV 带入制导核心。
    [[nodiscard]] bool ray(double u, double v, Vec3& out) const noexcept {
        if (!valid() || !std::isfinite(u) || !std::isfinite(v) || (width > 0 && (u < 0 || u > width - 1)) || (height > 0 && (v < 0 || v > height - 1))) {
            return false;
        }
        const double xd = (u - cx) / fx;
        const double yd = (v - cy) / fy;
        double x = xd;
        double y = yd;
        for (int i = 0; i < 20; ++i) {
            const double r2 = x * x + y * y;
            const double radial = 1 + r2 * (distortion[0] + r2 * (distortion[1] + r2 * distortion[4]));
            const double dx = 2 * distortion[2] * x * y + distortion[3] * (r2 + 2 * x * x);
            const double dy = distortion[2] * (r2 + 2 * y * y) + 2 * distortion[3] * x * y;
            if (!std::isfinite(radial) || radial <= 1e-12) {
                return false;
            }
            if (std::abs(x * radial + dx - xd) + std::abs(y * radial + dy - yd) < 1e-10) {
                out = Vec3{x, y, 1};
                return true;
            }
            x = (xd - dx) / radial;
            y = (yd - dy) / radial;
        }
        return false;
    }
};

struct GuidanceLoopConfig {
    int loop_hz = 50;
    double max_sample_age_s = 0.10;
    double sensor_timeout_s = 0.50;

    enum class OnUnhealthy : std::uint8_t {
        kHoldLastCommand = 0,  // 保持上一拍（限时）
        kSafeHover = 1,        // 零速度悬停
        kStop = 2,             // 不发，交给飞控 failsafe
    };
    OnUnhealthy on_unhealthy = OnUnhealthy::kHoldLastCommand;

    double hold_last_max_s = 0.20;
    double full_check_hz = 2.0;
    bool send_on_every_tick = true;
    GuidanceCameraModel cam;
};

// 整机启动配置（宿主侧 app 专用）定义在 src/app/guidance_app_params.hpp。

// ============================================================================
//  §5  预留实现声明（只有声明，没有实现）
// ============================================================================
//
// 真机/仿真实现落地前不要实例化。具体实现文件才 include 通信/检测头文件；
// 本头保持零外部依赖。落地时在 app/glue/ 实现，再由 main 链接 communicator。
//
//  class SimTruthInsSource   final : public GuidanceInsSource  { ... };
//  class MavlinkInsSource     final : public GuidanceInsSource  { ... };
//  class SimTruthTargetSource final : public GuidanceTargetSource { ... };
//  class VisionTargetSource   final : public GuidanceTargetSource { ... };
//  class MavlinkAccelSink     final : public GuidanceCommandSink { ... };
//  class Ros2AccelSink        final : public GuidanceCommandSink { ... };

}  // namespace pure_uav::guidance::flight
