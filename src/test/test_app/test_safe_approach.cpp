#include <cmath>
#include <cstdio>
#include <stdexcept>

#include "mission/mission_controller.hpp"

using namespace pure_uav;
using namespace pure_uav::app::mission;

namespace {

int checks = 0;

void check(bool condition, const char* message) {
    ++checks;
    if (!condition) {
        throw std::runtime_error(message);
    }
}

guidance::flight::GuidanceCameraModel ar0234CameraModel() {
    guidance::flight::GuidanceCameraModel cam;
    cam.width = 960;
    cam.height = 600;
    cam.fx = 297.643494;
    cam.fy = 297.675942;
    cam.cx = 475.626428;
    cam.cy = 297.740239;
    // 正装前视（简化无倾角，方便精确断言朝向符号）
    const double R[9] = {0.0, 0.0, 1.0,
                         1.0, 0.0, 0.0,
                         0.0, 1.0, 0.0};
    for (int i = 0; i < 9; ++i) cam.R_body_cam[i] = R[i];
    return cam;
}

MissionConfig safeApproachConfig() {
    MissionConfig cfg;
    cfg.takeoff_height_m = 1.0;
    cfg.engage_mode = EngageMode::kSafeApproach;
    cfg.target_mode = TargetMode::kVisual;
    cfg.allow_bbox_range = true;
    cfg.visual_plate_width_m = 0.135;
    cfg.target_class = 1;
    cfg.min_target_confidence = 0.35;
    cfg.target_confirm_frames = 3;
    cfg.target_confirm_window_s = 0.80;
    cfg.target_max_age_s = 0.40;
    cfg.target_lost_timeout_s = 1.0;
    cfg.target_max_range_m = 5.0;
    cfg.search_yaw_center_u_px = 475.63;
    cfg.search_yaw_deadband_px = 60.0;
    cfg.approach_standoff_m = 1.20;
    cfg.approach_hover_s = 2.0;
    cfg.approach_speed_mps = 0.35;
    cfg.approach_backoff_speed_mps = 0.25;
    cfg.approach_tolerance_m = 0.20;
    cfg.approach_max_travel_m = 3.0;
    cfg.approach_min_height_m = 0.50;
    cfg.approach_max_height_m = 2.00;
    cfg.approach_track_altitude = true;
    cfg.strike_timeout_s = 30.0;
    return cfg;
}

struct Harness {
    MissionController ctrl;
    MissionInput in;

    explicit Harness(MissionConfig cfg = safeApproachConfig()) : ctrl(cfg) {
        ctrl.setCameraModel(ar0234CameraModel());
        in.fcu_connected = in.preflight_ready = in.landed = true;
        in.guidance_ready = true;
        in.ins.has_position = in.ins.has_attitude = true;
        in.ins.p = {0.0, 0.0, 0.0};
        in.ins.v = {0.0, 0.0, 0.0};
        // 机头朝正北（单位四元数）
        in.ins.q[0] = 1.0;
        in.ins.q[1] = in.ins.q[2] = in.ins.q[3] = 0.0;
    }

    MissionOutput tick(double dt = 0.02) {
        in.now_s += dt;
        in.pose_time_s = in.now_s;
        return ctrl.tick(in);
    }

    void reachSearch() {
        in.start_requested = true;
        check(tick().state == MissionState::kPreflight, "did not enter preflight");
        in.start_requested = false;
        check(tick().state == MissionState::kOffboard, "did not enter offboard");
        in.offboard_stream_ready = true;
        check(tick().request == FlightRequest::kOffboard, "offboard request missing");
        in.offboard = true;
        check(tick().request == FlightRequest::kArm, "arm request missing");
        in.armed = true;
        check(tick().state == MissionState::kTakeoff, "did not enter takeoff");
        in.landed = false;
        in.ins.p.z = -1.0;
        for (int i = 0; i < 40 && ctrl.state() != MissionState::kSearch; ++i) {
            tick();
        }
        check(ctrl.state() == MissionState::kSearch, "did not reach search after takeoff");
    }

    void feedTarget(double u, double v, double w_px, bool has_stereo, double stereo_r) {
        in.target.boot_us += 100000;
        in.target.present = true;
        in.target.has_box = true;
        in.target.class_id = 1;
        in.target.conf = 0.85;
        in.target.u_px = u;
        in.target.v_px = v;
        in.target.w_px = w_px;
        in.target.h_px = w_px * 0.9;
        in.target.has_range = has_stereo;
        in.target.range_m = has_stereo ? stereo_r : 0.0;
        in.target_time_s = in.now_s + 0.02;
    }
};

void testNominalApproachAndHover() {
    Harness h;
    h.reachSearch();

    // 1. 距离 2.20 m（stereo=2.20, bbox≈2.20, w≈18.3px），连续 3 帧确认进入安全靠近
    for (int i = 0; i < 3; ++i) {
        h.feedTarget(475.6, 297.7, 18.3, true, 2.20);
        h.tick();
    }
    check(h.ctrl.state() == MissionState::kStrike, "confirmed target did not enter safe_approach");

    // 2. 远距靠近：应向前（+N）以 <= approach_speed_mps 飞行，且航向指正北
    h.feedTarget(475.6, 297.7, 18.3, true, 2.20);
    auto out = h.tick();
    check(out.setpoint && out.setpoint->mode == GuidanceMode::VELOCITY, "approach did not emit velocity setpoint");
    check(out.setpoint->vx > 0.10F && out.setpoint->vx <= 0.36F, "forward approach speed out of safe bounds");
    check(std::abs(out.setpoint->vy) < 0.05F, "unexpected lateral drift");
    check(out.setpoint->has_yaw && std::abs(out.setpoint->yaw) < 0.05F, "yaw not aligned to target");

    // 3. B+A 交叉校验拒帧：双目突跳到 4.8 m 而框宽仍显示 ~1.2 m（w=33.5px）→ 拒帧并原地悬停，绝不前冲
    h.in.ins.p.x = 1.0;
    h.feedTarget(475.6, 297.7, 33.5, true, 4.80);
    out = h.tick();
    check(out.setpoint && out.setpoint->mode == GuidanceMode::POSITION, "B+A mismatch must hold position instead of lunging forward");

    // 4. 过近保护（距离 0.85 m < 1.20 - 0.10 m）：连续几帧让 EMA 收敛到 <1.10 m，应主动后退（vx < 0）
    for (int i = 0; i < 15; ++i) {
        h.feedTarget(475.6, 297.7, 47.3, true, 0.85);
        out = h.tick();
    }
    check(out.setpoint && out.setpoint->mode == GuidanceMode::VELOCITY && out.setpoint->vx < -0.02F,
          "too-close protection did not actively back off");

    // 5. 框宽兜底（双目临时无效 has_range=false，框宽对应 1.20 m → w=33.5px）：稳定悬停满 2.0 s 自动返航降落
    for (int i = 0; i < 130 && h.ctrl.state() == MissionState::kStrike; ++i) {
        if (i % 5 == 0) {
            h.feedTarget(475.6, 297.7, 33.48, false, 0.0);
        }
        out = h.tick(0.02);
    }
    check(h.ctrl.state() == MissionState::kReturnHome && h.ctrl.reason() == MissionReason::kNone,
          "safe hover completion did not cleanly enter return_home");

    // 6. 返航回起飞点并降落完成
    h.in.ins.p = {0.0, 0.0, -1.0};
    for (int i = 0; i < 40 && h.ctrl.state() != MissionState::kLanding; ++i) {
        h.tick();
    }
    check(h.ctrl.state() == MissionState::kLanding, "did not enter landing after return");
    h.in.offboard = false;
    h.in.landed = true;
    h.in.armed = false;
    out = h.tick();
    check(out.state == MissionState::kCompleted, "did not complete after landed & disarmed");
}

void testGeofenceAndTargetLoss() {
    Harness h;
    h.reachSearch();
    for (int i = 0; i < 3; ++i) {
        h.feedTarget(475.6, 297.7, 18.3, true, 2.20);
        h.tick();
    }
    check(h.ctrl.state() == MissionState::kStrike, "did not enter safe_approach");

    // 电子围栏：已飞到距起飞点 3.1 m（超过 max_travel=3.0 m），即使板在更远处也禁止继续外飞
    h.in.ins.p.x = 3.1;
    h.feedTarget(475.6, 297.7, 18.3, true, 2.20);
    auto out = h.tick();
    check(out.setpoint && out.setpoint->mode == GuidanceMode::VELOCITY && out.setpoint->vx <= 1e-4F,
          "geofence failed to clamp outward velocity");

    // 目标丢失：先原地悬停，超过 target_lost_timeout_s(1.0s) 后退回 kSearch
    for (int i = 0; i < 20; ++i) {
        out = h.tick(0.02);
    }
    check(h.ctrl.state() == MissionState::kStrike && out.setpoint && out.setpoint->mode == GuidanceMode::POSITION,
          "target loss did not hold position");
    for (int i = 0; i < 40 && h.ctrl.state() == MissionState::kStrike; ++i) {
        out = h.tick(0.02);
    }
    check(h.ctrl.state() == MissionState::kSearch, "prolonged target loss did not return to search");
}

}  // namespace

int main() {
    try {
        testNominalApproachAndHover();
        testGeofenceAndTargetLoss();
        std::printf("PASS: %d safe_approach B+A mission tests\n", checks);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "FAIL: %s\n", e.what());
        return 1;
    }
}
