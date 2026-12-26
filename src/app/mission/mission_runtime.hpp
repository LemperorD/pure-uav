#pragma once

#include <cstdint>
#include <optional>

#include "mission/mission_controller.hpp"

namespace pure_uav::app::mission {

struct FlightFeedback {
    MissionInput input;  // 只使用飞控字段；控制事件由 RuntimeSignals 提供。
    std::uint64_t session = 0;
    bool supported = false;
};

// 组合根注入真实通信或假飞控。所有函数均不等待 ACK，不启动线程。
class MissionFlightPort {
  public:
    virtual ~MissionFlightPort() = default;
    virtual FlightFeedback feedback(double now_s) = 0;
    virtual bool send(const GuidanceCmd& command, std::uint64_t session) = 0;
    // 搜索段原地 yaw_rate：不占用 GuidanceCmd 的 type_mask 契约。
    // hold_ned 是位置保持点，避免只保持“当前位置”时被吹偏。
    // 默认 true 让只实现 send 的假飞控保持可用；真实端口覆盖。
    virtual bool sendYawRate(float /*yaw_rate_rps*/, const Vec3& /*hold_ned*/, std::uint64_t /*session*/) {
        return true;
    }
    virtual bool request(FlightRequest request, std::uint64_t session) = 0;
};

class MissionGuidancePort {
  public:
    virtual ~MissionGuidancePort() = default;
    virtual bool ready() const = 0;
    virtual bool reset() = 0;
    // 末段视觉已经贴近目标时，允许在短暂丢框期间沿用最后一条有效速度指令。
    virtual void setTerminalCommit(bool /*active*/) {
    }
    // 仅计算，不能自行向飞控发送。Runtime 统一仲裁指令出口。
    virtual std::optional<GuidanceCmd> step(const MissionInput& input) = 0;
};

// main 与任务层的唯一输入契约。后续检测/裁判适配器也只填此结构。
struct RuntimeSignals {
    double now_s = 0.0;  // steady_clock::time_since_epoch，秒。
    bool start_requested = false;
    bool return_requested = false;
    bool manual_takeover = false;
    bool navigation_ready = false;
    std::uint64_t navigation_generation = 0;
    bool strike_confirmed = false;
    bool armor_contact_active = false;
    guidance::flight::GuidanceTargetSample target;
    double target_time_s = -1.0;
    // 目标 boot_us 为主机单调微秒时由 Runtime 按最新飞控位姿时间基对齐，避免丢帧或时间倒退。
    bool target_boot_needs_anchor = false;
};

struct RuntimeConfig {
    MissionConfig mission;
    bool send_enabled = false;
    double prestream_s = 1.5;
    double max_setpoint_gap_s = 0.20;
};

struct RuntimeStatus {
    MissionOutput mission;
    Vec3 position_ned;  // 最近一拍任务看到的导航位置（PX4 本地 NED，调试用）。
    std::uint64_t setpoints_sent = 0;
    std::uint64_t requests_sent = 0;
    std::uint64_t would_send = 0;
};

class MissionRuntime {
  public:
    MissionRuntime(RuntimeConfig config, MissionFlightPort& flight, MissionGuidancePort* guidance = nullptr);
    const RuntimeStatus& tick(const RuntimeSignals& signals);
    // 停止只有释放控制权；无后台线程或排队命令。调用后 tick 不会恢复发送。
    void stop();
    [[nodiscard]] const RuntimeStatus& status() const;
    // 最近一拍交给状态机的输入；ROI 先验需要当前机体系位姿，不能只看 status 的位置。
    [[nodiscard]] const MissionInput& lastInput() const {
        return last_input_;
    }
    [[nodiscard]] bool hasHome() const {
        return controller_.hasHome();
    }
    [[nodiscard]] Vec3 homeNed() const {
        return controller_.homeNed();
    }
    void setCameraModel(const guidance::flight::GuidanceCameraModel& cam) {
        controller_.setCameraModel(cam);
    }

  private:
    void fail(MissionReason reason, double now_s);
    void clearStream();
    RuntimeConfig config_;
    MissionController controller_;
    MissionFlightPort& flight_;
    MissionGuidancePort* guidance_;
    RuntimeStatus status_;
    std::optional<std::uint64_t> session_;
    std::uint64_t navigation_generation_ = 0;
    double stream_started_s_ = -1.0;
    double last_sent_s_ = -1.0;
    double last_now_s_ = 0.0;
    bool stopped_ = false;
    MissionInput last_input_{};
};

}  // namespace pure_uav::app::mission
