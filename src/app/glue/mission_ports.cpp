#include "glue/mission_ports.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>

#include "runtime/guidance_ports.hpp"

namespace pure_uav::app {
namespace {
int poseMaxAgeMs(double age_s) {
    if (!std::isfinite(age_s) || age_s <= 0 || age_s > std::numeric_limits<int>::max() / 1000.0) {
        throw std::invalid_argument("mission pose age cannot be represented in milliseconds");
    }
    return static_cast<int>(std::ceil(age_s * 1000.0));
}
}  // namespace

MavlinkMissionPort::MavlinkMissionPort(Communicator& comm, double pose_max_age_s, int heartbeat_max_age_ms, PreflightConfig preflight, MissionPortOptions options)
    : comm_(comm), pose_max_age_ms_(poseMaxAgeMs(pose_max_age_s)), heartbeat_max_age_ms_(heartbeat_max_age_ms), preflight_(preflight), options_(options) {
}

mission::FlightFeedback MavlinkMissionPort::feedback(double now_s) {
    mission::FlightFeedback result;
    result.session = comm_.reconnectCount();
    result.supported = comm_.getAutopilot() == autopilot::PX4;
    const bool session_stable = has_preflight_session_ && preflight_session_ == result.session;
    if (!has_preflight_session_ || preflight_session_ != result.session) {
        preflight_session_ = result.session;
        has_preflight_session_ = true;
    }
    if (session_ != result.session) {
        session_ = result.session;
        pose_boot_us_ = 0;
        pose_time_s_ = -1.0;
    }
    auto& input = result.input;
    input.now_s = now_s;
    const auto heartbeat_age = comm_.lastHeartbeatAgeMs();
    input.fcu_connected = comm_.isConnected() && heartbeat_age >= 0 && heartbeat_age <= heartbeat_max_age_ms_;
    input.armed = comm_.isArmed();
    input.offboard = comm_.getCustomMode() == px4_mode::OFFBOARD;
    LandedState landed;
    const bool have_landed = comm_.getLandedState(landed);
    input.landed = have_landed && landed.state == 1;

    Attitude attitude;
    LocalPosition position;
    int64_t attitude_ns = 0;
    int64_t position_ns = 0;
    const int attitude_limit_ms = std::max(pose_max_age_ms_, preflight_.config().attitude_max_age_ms);
    const int position_limit_ms = std::max(pose_max_age_ms_, preflight_.config().local_position_max_age_ms);
    const bool attitude_ok = comm_.getAttitude(attitude, attitude_limit_ms, &attitude_ns);
    const bool position_ok = comm_.getLocalPosition(position, position_limit_ms, &position_ns);
    if (attitude_ok && position_ok && makeGuidanceIns(attitude, position, 0.25, input.ins)) {
        if (input.ins.boot_us > pose_boot_us_) {
            pose_boot_us_ = input.ins.boot_us;
            pose_time_s_ = static_cast<double>(std::min(attitude_ns, position_ns)) * 1e-9;
        } else if (input.ins.boot_us < pose_boot_us_) {
            // 不能沿用飞控重启前的本地返航点。
            input.ins.has_position = false;
        }
        input.pose_time_s = pose_time_s_;  // 重读缓存或重复 boot 时间戳不刷新年龄。
    }

    // 下视测距与姿态/位置不同源、不同频，单独挂上去。
    // 100 ms 的窗口对应 50 Hz 上报（2 帧容错）：超过就说明激光断了，宁可退回 EKF 高度，
    // 也不能拿一条旧读数当低空定高基准。
    DistanceDown distance_down;
    if (comm_.getDistanceDown(distance_down, 100)) {
        attachDistanceDown(distance_down, 0.1, input.ins);
    } else {
        input.ins.has_range = false;
    }

    SystemTime system_time;
    const bool system_time_ok = comm_.getSystemTime(system_time, preflight_.config().system_time_max_age_ms);
    EstimatorStatus estimator;
    const bool estimator_ok = comm_.getEstimatorStatus(estimator, 1000);
    Battery battery;
    const bool battery_seen = comm_.getCountBattery() > 0 && comm_.getBattery(battery);

    PreflightInput preflight_input;
    preflight_input.connected = input.fcu_connected;
    preflight_input.target_locked = comm_.targetLocked();
    preflight_input.autopilot_px4 = result.supported;
    preflight_input.session_stable = session_stable;
    preflight_input.armed = input.armed;
    preflight_input.landed = input.landed;
    preflight_input.mode = comm_.getCustomMode();
    preflight_input.heartbeat_age_ms = heartbeat_age;
    preflight_input.attitude_seen = attitude_ok;
    preflight_input.attitude_age_ms = comm_.attitudeAgeMs();
    preflight_input.attitude = attitude;
    preflight_input.position_seen = position_ok;
    preflight_input.position_age_ms = comm_.localPositionAgeMs();
    preflight_input.position = position;
    preflight_input.battery_seen = battery_seen;
    preflight_input.battery = battery;
    preflight_input.system_time_seen = system_time_ok;
    preflight_input.system_time_age_ms = comm_.systemTimeAgeMs();
    preflight_input.ignore_battery = options_.ignore_battery;
    preflight_input.skip_system_time = options_.skip_system_time;
    preflight_input.require_ekf_pos = options_.require_ekf_pos;
    preflight_input.estimator_seen = estimator_ok;
    preflight_input.estimator_age_ms = comm_.estimatorStatusAgeMs();
    preflight_input.estimator_flags = estimator.flags;

    const PreflightResult preflight = preflight_.evaluate(preflight_input);
    input.preflight_ready = preflight.ok;
    if (!preflight.ok && preflight.reason != last_preflight_reason_) {
        std::fprintf(stderr, "[PREFLIGHT] %s\n", preflight.reason.c_str());
        last_preflight_reason_ = preflight.reason;
    } else if (preflight.ok && !last_preflight_reason_.empty()) {
        std::fprintf(stderr, "[PREFLIGHT] ready\n");
        last_preflight_reason_.clear();
    }

    if (comm_.reconnectCount() != result.session) {
        input.fcu_connected = input.preflight_ready = false;
        input.ins = {};
    }
    return result;
}

bool MavlinkMissionPort::send(const GuidanceCmd& command, std::uint64_t session) {
    return comm_.pushGuidanceCmdForSession(command, session);
}

bool MavlinkMissionPort::sendYawRate(float yaw_rate_rps, const Vec3& hold_ned, std::uint64_t session) {
    return comm_.sendYawRateForSession(hold_ned.x, hold_ned.y, hold_ned.z, yaw_rate_rps, session);
}

bool MavlinkMissionPort::request(mission::FlightRequest request, std::uint64_t session) {
    switch (request) {
        case mission::FlightRequest::kOffboard:
            return comm_.requestOffboardForSession(session);
        case mission::FlightRequest::kArm:
            return comm_.requestArmForSession(session);
        case mission::FlightRequest::kLand:
            return comm_.requestLandForSession(session);
        case mission::FlightRequest::kNone:
            return true;
    }
    return false;
}

MissionGuidanceRunner::MissionGuidanceRunner(GuidanceAppParams params) : params_(std::move(params)), log_(params_.log) {
    std::string log_error;
    if (!log_.init(log_error)) {
        std::fprintf(stderr, "[GUIDANCE] %s；本次只输出到 stdout\n", log_error.c_str());
    }
    reset();
}

bool MissionGuidanceRunner::ready() const {
    return loop_ && loop_->initialized();
}

bool MissionGuidanceRunner::reset() {
    loop_.reset();
    ins_.value = {};
    ins_.delivered_us = 0;
    target_.value = {};
    target_.delivered_us = 0;
    terminal_commit_ = false;
    last_terminal_cmd_.reset();
    last_terminal_cmd_s_ = -1.0;
    loop_.emplace(params_.guidance, params_.loop, ins_, target_, sink_);
    if (!loop_->init()) {
        loop_.reset();
        return false;
    }
    log_.event("strike-reset");
    return true;
}

void MissionGuidanceRunner::setTerminalCommit(bool active) {
    terminal_commit_ = active;
    if (!active) {
        last_terminal_cmd_.reset();
        last_terminal_cmd_s_ = -1.0;
    }
}

std::optional<GuidanceCmd> MissionGuidanceRunner::step(const mission::MissionInput& input) {
    if (!ready()) {
        return std::nullopt;
    }
    ins_.value = input.ins;
    target_.value = input.target;
    flight::GuidanceOutput output;
    const auto status = loop_->run_once(&output);
    // 先把这一拍交给日志（内部自检开关、重复帧、抽稀），再做接受/拒绝判断。
    log_.record(output, params_.guidance, loop_->stats());
    if (status != flight::GuidanceLoopStatus::kOk || !output.valid || output.health != flight::GuidanceInputHealth::kOk) {
        // 已经贴到装甲板时，相机可能因为距离过近/视场裁切而丢框；
        // 末段短暂沿用最后一条有效速度指令，不要立刻退回搜索点。
        if (terminal_commit_ && last_terminal_cmd_ && input.now_s >= last_terminal_cmd_s_ && input.now_s - last_terminal_cmd_s_ <= 5.0) {
            return last_terminal_cmd_;
        }
        return std::nullopt;
    }
    if (params_.terminal_speed_mps > 0.0 && norm(output.los_hat_ned) > 1e-6) {
        // PPN 的 a=N(ω×v_M) 在悬停 v_M≈0 时恒为零，不能靠它从悬停起飞撞板。
        // 末段改为沿当前视线速度闭环：PX4 速度环会同时把高度保持住，
        // 避免加速度模式零 z 指令导致的缓降/擦地。los_hat_ned 已是 NED 单位矢量。
        const Vec3 los = output.los_hat_ned / norm(output.los_hat_ned);
        GuidanceCmd cmd;
        cmd.mode = GuidanceMode::VELOCITY;
        cmd.vx = static_cast<float>(los.x * params_.terminal_speed_mps);
        cmd.vy = static_cast<float>(los.y * params_.terminal_speed_mps);
        // 撞击段必须保持高度：目标框中心可能落在装甲下方的底座上，
        // 若照 los.z 给 vz，无人机会被“目标在下方”带着一路俯冲擦地。
        cmd.vz = 0.0F;
        if (terminal_commit_) {
            last_terminal_cmd_ = cmd;
            last_terminal_cmd_s_ = input.now_s;
        }
        return cmd;
    }
    return makeGuidanceCmd(output);
}

bool MissionGuidanceRunner::InsSource::poll(flight::GuidanceInsSample& out) {
    if (value.boot_us == 0 || value.boot_us <= delivered_us) {
        return false;
    }
    delivered_us = value.boot_us;
    out = value;
    return true;
}
bool MissionGuidanceRunner::InsSource::alive() const {
    return true;
}
bool MissionGuidanceRunner::TargetSource::poll(flight::GuidanceTargetSample& out) {
    if (value.boot_us == 0 || value.boot_us <= delivered_us) {
        return false;
    }
    delivered_us = value.boot_us;
    out = value;
    return true;
}
bool MissionGuidanceRunner::TargetSource::alive() const {
    return true;
}

}  // namespace pure_uav::app
