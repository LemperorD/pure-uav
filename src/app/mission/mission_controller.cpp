#include "mission/mission_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

namespace pure_uav::app::mission {
namespace {

bool finite(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

bool fresh(double now_s, double sample_s, double max_age_s) {
    return std::isfinite(sample_s) && sample_s >= 0.0 && sample_s <= now_s && now_s - sample_s <= max_age_s;
}

bool terminal(MissionState state) {
    return state == MissionState::kCompleted || state == MissionState::kAborted;
}

// 姿态四元数 [w,x,y,z]（机体→世界）→ NED 航向角（北为 0，顺时针为正）。
double yawFromQuat(const double q[4]) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

// 俯仰角（rad）。低空撞击段唯一的"机体还站着吗"的判据：
// 20261207_142928 实测 t=40 起 pitch 锁死在 -83.4°、throttle 温度指令 xyz[2]=-1.00，
// 之后 50 s 全是机头戳在板上顶着，看图只能看到"退不出来"，日志里却是姿态早废了。
double pitchFromQuat(const double q[4]) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    const double sinp = 2.0 * (w * y - z * x);
    return (std::abs(sinp) >= 1.0) ? std::copysign(1.5707963267948966, sinp) : std::asin(sinp);
}

double rollFromQuat(const double q[4]) {
    const double w = q[0], x = q[1], y = q[2], z = q[3];
    return std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
}

// 机体系 FRD → 世界系 NED 四元数旋转（与 guidance/quat.cpp 完全一致，避免 mission_core 增加库依赖）。
Vec3 rotateBodyToNed(const double q[4], const Vec3& v) {
    const Vec3 u{q[1], q[2], q[3]};
    const double w = q[0];
    const Vec3 t{2.0 * (u.y * v.z - u.z * v.y),
                 2.0 * (u.z * v.x - u.x * v.z),
                 2.0 * (u.x * v.y - u.y * v.x)};
    return Vec3{v.x + w * t.x + (u.y * t.z - u.z * t.y),
                v.y + w * t.y + (u.z * t.x - u.x * t.z),
                v.z + w * t.z + (u.x * t.y - u.y * t.x)};
}

double wrapPi(double angle) {
    constexpr double kPi = 3.14159265358979323846;
    while (angle > kPi) {
        angle -= 2.0 * kPi;
    }
    while (angle < -kPi) {
        angle += 2.0 * kPi;
    }
    return angle;
}

bool airborneStage(MissionState state) {
    return state == MissionState::kTakeoff || state == MissionState::kCruise || state == MissionState::kSearch || state == MissionState::kStrike || state == MissionState::kPress ||
           state == MissionState::kRecoil || state == MissionState::kReturnHome;
}

GuidanceCmd positionCommand(const Vec3& position) {
    GuidanceCmd command;
    command.mode = GuidanceMode::POSITION;
    command.x = static_cast<float>(position.x);
    command.y = static_cast<float>(position.y);
    command.z = static_cast<float>(position.z);
    return command;
}

GuidanceCmd velocityCommand(const Vec3& velocity) {
    GuidanceCmd command;
    command.mode = GuidanceMode::VELOCITY;
    command.vx = static_cast<float>(velocity.x);
    command.vy = static_cast<float>(velocity.y);
    command.vz = static_cast<float>(velocity.z);
    return command;
}

GuidanceCmd positionVelocityCommand(const Vec3& position, const Vec3& velocity) {
    GuidanceCmd command;
    command.mode = GuidanceMode::POS_WITH_VEL_FEEDFORWARD;
    command.x = static_cast<float>(position.x);
    command.y = static_cast<float>(position.y);
    command.z = static_cast<float>(position.z);
    command.vx = static_cast<float>(velocity.x);
    command.vy = static_cast<float>(velocity.y);
    command.vz = static_cast<float>(velocity.z);
    return command;
}

// 仿真里 x500 的机体前表面在质心前方约 0.177 m；末段用视觉把机头对正板法向，
// 然后沿已知法向压进去，接触点才会落在板中心，而不是放大代理的上沿。
constexpr double kTargetMinAspect = 0.35;
constexpr double kTargetMaxAspect = 2.60;
constexpr double kTargetMinWidthPx = 6.0;
constexpr double kTargetMaxWidthPx = 180.0;
constexpr double kTargetMinHeightPx = 5.0;
constexpr double kTargetMaxHeightPx = 140.0;
// 确认/末段只接受画面中央附近的目标框；远处右侧的红色灯带/竖框会被挡掉。
constexpr double kTargetCenterGateUPx = 140.0;
// 下界原为 120（v<=300），但实测板心稳态在 v=294~334：相机水平安装 + 机体
// 略高于板心，板本来就落在画面下部。300 恰好压在板上，好轮 v=294~300 擦边
// 通过、盲轮 v=314~334 全被拒，20 px 姿态差就决定整轮 0 击还是 6 击。
// 放到 160（v<=340）后与 detection_runtime 的 plausible 门限一致。
constexpr double kTargetCenterGateVPx = 160.0;
constexpr double kTargetImageCenterVPx = 180.0;
// 相机比机体装甲面高多少由模型决定，已移到 MissionConfig；这里只保留图像中心。
constexpr double kVerticalFyPx = 510.0;
// 640x360 仿真相机的水平焦距；框宽反算距离 r ≈ fx * plate_width / w_px。
constexpr double kHorizontalFocalPx = 465.741;

double targetVCenterPx(double range_m, double camera_height_above_body_m) {
    const double range = std::clamp(std::isfinite(range_m) && range_m > 0.1 ? range_m : 2.5, 1.0, 5.0);
    return kTargetImageCenterVPx + camera_height_above_body_m * kVerticalFyPx / range;
}
// 搜索点视觉垂直对中门限：15 px（2.5 m 处约 5 cm），比对正段 4 px 宽。
constexpr double kSearchVerticalDeadbandPx = 15.0;
// 末段对正：3 px 死区、保持 0.25 s；2 s 内对不正就按已知法向压进去。
// 相机横向偏置与像素偏置由 MissionConfig 给出（x500 占位机缩放后约 -3.28 px）。
constexpr double kStrikeAlignDeadbandPx = 3.0;
constexpr double kStrikeAlignVDeadbandPx = 4.0;
constexpr double kStrikeAltitudeHoldGain = 0.5;     // 1/s：用 INS 高度误差补前飞下沉
constexpr double kStrikeVerticalSpeedLimit = 0.08;  // m/s，NED 正向下
// 压入高度的机体几何补偿（NED 向上为正）。
// 实测：+0.030 会把命中从 6~7 击打到 0~1 击（000210/000446），因为上抬后滑橇
// 从板上沿掠过、接触时间不足以累积冲量；接触点偏低是“沿板面下滑”的结果，
// 不是固定偏置，不能靠整体上抬修。当前保持 0，留作可调。
constexpr double kStrikeHeightBiasM = 0.0;
constexpr double kRetreatClimbMps = 0.8;            // 后撤同时爬高，避开塔身再返航
constexpr double kStrikeAlignHoldS = 0.25;
// 撞板掉高后的恢复爬升速度（NED 向上），只爬升不纠横向，保证低空也能起来。
constexpr double kStrikeLostAltitudeClimbMps = 0.70;
// 连续撞击时间窗的收尾余量：剩余不足这么多秒就不再起新一轮（一轮后撤+压入约 1.2 s）。
constexpr double kMultiHitLastCycleMarginS = 1.40;
// 单轮没撞到时允许重试的最小剩余时间（重试本身要 ~1.5 s）。
constexpr double kMultiHitRetryMarginS = 2.50;
// 连续两次单轮失败就不再重试，避免在窗口里空转。
constexpr int kMultiHitMaxMiss = 2;
constexpr double kStrikeAlignTimeoutS = 1.0;
constexpr double kStrikeAlignGainRpsPerPx = 0.006;

}  // namespace

MissionController::MissionController(MissionConfig config) : config_(config) {
    const double positive[] = {config.takeoff_height_m,    config.position_tolerance_m, config.settled_speed_mps,  config.settle_time_s,     config.pose_max_age_s,     config.target_max_age_s, config.target_lost_timeout_s,
                               config.preflight_timeout_s, config.setup_timeout_s,      config.takeoff_timeout_s,  config.search_timeout_s,  config.strike_timeout_s,   config.return_timeout_s, config.landing_timeout_s,
                               config.mission_timeout_s,   config.request_retry_s,      config.retreat_distance_m, config.retreat_speed_mps, config.target_max_range_m, config.cruise_timeout_s, config.strike_speed_mps};
    for (double value : positive) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("mission: distances, speeds and durations must be finite and positive");
        }
    }
    if (!std::isfinite(config.search_north_m) || !std::isfinite(config.search_east_m) || !std::isfinite(config.search_altitude_m) || config.search_altitude_m < -config.takeoff_height_m || config.search_altitude_m > config.takeoff_height_m) {
        throw std::invalid_argument("mission: invalid auxiliary search waypoint");
    }
    if (!std::isfinite(config.strike_north_m) || !std::isfinite(config.strike_east_m) || !std::isfinite(config.strike_altitude_m) || config.strike_altitude_m < -config.takeoff_height_m || config.strike_altitude_m > config.takeoff_height_m) {
        throw std::invalid_argument("mission: invalid strike waypoint");
    }
    if (!std::isfinite(config.strike_normal_north_m) || !std::isfinite(config.strike_normal_east_m) || !std::isfinite(config.strike_normal_down_m) || !std::isfinite(config.strike_standoff_m) || config.strike_standoff_m <= 0.0) {
        throw std::invalid_argument("mission: invalid strike normal/standoff");
    }
    if (!std::isfinite(config.impact_hold_s) || config.impact_hold_s < 0.0) {
        throw std::invalid_argument("mission: invalid impact hold duration");
    }
    if (!std::isfinite(config.press_duration_s) || config.press_duration_s < 0.0 || !std::isfinite(config.press_depth_m) || config.press_depth_m <= 0.0 || !std::isfinite(config.press_forward_speed_mps) ||
        config.press_forward_speed_mps < 0.0 || !std::isfinite(config.press_altitude_offset_m) || std::abs(config.press_altitude_offset_m) > config.takeoff_height_m || !std::isfinite(config.press_contact_loss_timeout_s) ||
        config.press_contact_loss_timeout_s <= 0.0 || !std::isfinite(config.press_wall_timeout_s) || config.press_wall_timeout_s < 0.0 || !std::isfinite(config.press_recover_backoff_m) ||
        config.press_recover_backoff_m <= 0.0 || !std::isfinite(config.press_recover_timeout_s) || config.press_recover_timeout_s <= 0.0 ||
        !std::isfinite(config.press_reapply_timeout_s) || config.press_reapply_timeout_s <= 0.0 ||
        !std::isfinite(config.press_exit_backoff_m) || config.press_exit_backoff_m <= 0.0 || config.press_max_recover_count < 0 || config.press_max_episodes < 0) {
        throw std::invalid_argument("mission: invalid press parameters");
    }
    const double positive_yaw[] = {config.search_yaw_rate_rps, config.search_yaw_gain_rps_per_px, config.search_yaw_center_u_px, config.search_yaw_sweep_rad};
    for (double value : positive_yaw) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("mission: invalid search yaw scan parameters");
        }
    }
    if (!std::isfinite(config.search_yaw_deadband_px) || config.search_yaw_deadband_px < 0.0 || config.search_yaw_deadband_px >= config.search_yaw_center_u_px || config.search_yaw_rate_rps > 1.0) {
        throw std::invalid_argument("mission: invalid search yaw deadband/rate");
    }
    if (!std::isfinite(config.search_yaw_candidate_hold_s) || config.search_yaw_candidate_hold_s < 0.0 || !std::isfinite(config.search_yaw_candidate_rate_rps) || config.search_yaw_candidate_rate_rps < 0.0 || config.search_yaw_candidate_rate_rps > 1.0) {
        throw std::invalid_argument("mission: invalid search yaw candidate hold/rate");
    }
    if (!std::isfinite(config.camera_height_above_body_m) || config.camera_height_above_body_m <= 0.0 || !std::isfinite(config.camera_forward_offset_m) || std::abs(config.camera_forward_offset_m) > 1.0 || !std::isfinite(config.camera_lateral_offset_m) || std::abs(config.camera_lateral_offset_m) > 1.0 ||
        !std::isfinite(config.roi_size_px) || config.roi_size_px < 0.0 || config.roi_size_px > 640.0 || !std::isfinite(config.roi_max_range_m) || config.roi_max_range_m < 0.5 || !std::isfinite(config.strike_align_u_offset_px) ||
        !std::isfinite(config.strike_vertical_gain_m_per_px) || config.strike_vertical_gain_m_per_px <= 0.0 || !std::isfinite(config.strike_altitude_trim_limit_m) || config.strike_altitude_trim_limit_m <= 0.0) {
        throw std::invalid_argument("mission: invalid camera/visual alignment geometry");
    }
    if (!std::isfinite(config.min_target_confidence) || config.min_target_confidence < 0.0 || config.min_target_confidence > 1.0 || config.target_class < -1 || config.target_confirm_frames == 0 || !std::isfinite(config.target_confirm_window_s) || config.target_confirm_window_s < 0.0 ||
        (config.target_confirm_window_s > 0.0 && config.target_confirm_frames > 16) || config.takeoff_height_m <= config.position_tolerance_m || config.takeoff_height_m > std::numeric_limits<float>::max() / 4.0) {
        throw std::invalid_argument("mission: invalid target selection or takeoff tolerance");
    }
    const double positive_low_visual[] = {config.visual_engage_range_m, config.visual_front_offset_m, config.visual_approach_speed_mps, config.visual_strike_speed_mps, config.visual_recheck_backoff_m,
                                          config.visual_recheck_timeout_s, config.visual_recheck_arrive_timeout_s, config.visual_detach_climb_mps, config.visual_plate_width_m};
    for (double value : positive_low_visual) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("mission: low_visual speeds/distances must be finite and positive");
        }
    }
    if (!std::isfinite(config.visual_press_depth_m) || config.visual_press_depth_m < 0.0 || config.visual_press_depth_m > config.visual_front_offset_m || !std::isfinite(config.visual_contact_height_bias_m) ||
        std::abs(config.visual_contact_height_bias_m) > 0.15 || !std::isfinite(config.visual_detach_hold_s) || config.visual_detach_hold_s < 0.0 || config.visual_recheck_confirm_frames == 0) {
        throw std::invalid_argument("mission: invalid low_visual offset/detach parameters");
    }
    if (!std::isfinite(config.approach_standoff_m) || config.approach_standoff_m < 0.50 || config.approach_standoff_m > 5.0 ||
        !std::isfinite(config.approach_hover_s) || config.approach_hover_s < 0.5 || config.approach_hover_s > 60.0 ||
        !std::isfinite(config.approach_speed_mps) || config.approach_speed_mps <= 0.0 || config.approach_speed_mps > 1.5 ||
        !std::isfinite(config.approach_backoff_speed_mps) || config.approach_backoff_speed_mps <= 0.0 || config.approach_backoff_speed_mps > 1.0 ||
        !std::isfinite(config.approach_tolerance_m) || config.approach_tolerance_m < 0.05 || config.approach_tolerance_m > 1.0 ||
        !std::isfinite(config.approach_max_travel_m) || config.approach_max_travel_m < 0.5 || config.approach_max_travel_m > 20.0 ||
        !std::isfinite(config.approach_min_height_m) || config.approach_min_height_m < 0.30 || config.approach_min_height_m > 5.0 ||
        !std::isfinite(config.approach_max_height_m) || config.approach_max_height_m < config.approach_min_height_m || config.approach_max_height_m > 5.0) {
        throw std::invalid_argument("mission: invalid safe_approach safety parameters");
    }
    std::printf("[MISSION] cfg search=(%.3f,%.3f,alt=%.3f) takeoff=%.3f camera_h=%.3f u_off=%.2f v_gain=%.6f trim=%.3f roi=%.0fpx\n", config_.search_north_m, config_.search_east_m, config_.search_altitude_m, config_.takeoff_height_m, config_.camera_height_above_body_m, config_.strike_align_u_offset_px,
                config_.strike_vertical_gain_m_per_px, config_.strike_altitude_trim_limit_m, config_.roi_size_px);
    if (config_.engage_mode == EngageMode::kSafeApproach) {
        std::printf("[MISSION] safe_approach standoff=%.2fm hover=%.1fs speed=%.2fm/s max_travel=%.1fm alt=[%.2f,%.2f]m plate_w=%.3fm\n",
                    config_.approach_standoff_m, config_.approach_hover_s, config_.approach_speed_mps,
                    config_.approach_max_travel_m, config_.approach_min_height_m, config_.approach_max_height_m,
                    config_.visual_plate_width_m);
    }
    std::printf("[MISSION] timing strike_timeout=%.2f search_timeout=%.2f cruise_timeout=%.2f\n", config_.strike_timeout_s, config_.search_timeout_s, config_.cruise_timeout_s);
}

void MissionController::setCameraModel(const guidance::flight::GuidanceCameraModel& cam) {
    if (!cam.valid() || cam.width <= 0 || cam.height <= 0) {
        return;
    }
    cam_width_ = static_cast<double>(cam.width);
    cam_height_ = static_cast<double>(cam.height);
    cam_fx_ = cam.fx;
    cam_fy_ = cam.fy;
    cam_cx_ = cam.cx;
    cam_cy_ = cam.cy;
    for (std::size_t i = 0; i < 9; ++i) {
        cam_R_body_cam_[i] = cam.R_body_cam[i];
    }
}

void MissionController::reset() {
    const double w = cam_width_, h = cam_height_, fx = cam_fx_, fy = cam_fy_, cx = cam_cx_, cy = cam_cy_;
    const auto R = cam_R_body_cam_;
    *this = MissionController(config_);
    cam_width_ = w;
    cam_height_ = h;
    cam_fx_ = fx;
    cam_fy_ = fy;
    cam_cx_ = cx;
    cam_cy_ = cy;
    cam_R_body_cam_ = R;
}

void MissionController::cancel(MissionReason reason, double now_s) {
    if (!terminal(state_)) {
        abort(reason, now_s);
    }
}

void MissionController::enter(MissionState state, double now_s) {
    state_ = state;
    entered_s_ = now_s;
    settled_since_s_ = -1.0;
    last_request_s_ = -1.0;
    confirmed_frames_ = 0;
    holding_after_loss_ = false;
    if (state == MissionState::kStrike) {
        strike_attempted_ = true;
        // kLowVisual 只跳过“等机头对正”的冻结门，不跳过 standoff：板面是 27.5° 斜面、
        // 板心下方 0.5 m 就是基地底座，板高横向直撞会先撞底座（20261209_202531 实测
        // roll 171°、armor episodes=0）。末端仍沿已验证的法向线压入。
        const bool direct_rehit = rehit_direct_push_;
        const bool direct_low_visual = lowVisual();
        strike_aligned_ = config_.target_mode == TargetMode::kKnownPose || direct_rehit || direct_low_visual;
        strike_align_since_s_ = -1.0;
        strike_approach_latched_ = direct_rehit;
        rehit_direct_push_ = false;
        strike_stall_since_s_ = -1.0;
        visual_recheck_arrived_s_ = -1.0;
        visual_recheck_detect_s_ = -1.0;
        confirm_hit_count_ = 0;
        approach_range_filt_m_ = -1.0;
        approach_last_seen_s_ = -1.0;
        approach_last_target_boot_us_ = 0;
        approach_jump_count_ = 0;
        approach_hover_elapsed_s_ = 0.0;
        approach_last_tick_s_ = now_s;
        approach_diag_last_s_ = -1.0;
        approach_hold_ned_ = Vec3{};
        has_approach_hold_ = false;
    }
    if (state == MissionState::kRecoil) {
        // 低空复检：每轮后撤开始都重新计时，到位后才认“重新检测到目标”。
        visual_recheck_arrived_s_ = -1.0;
        visual_recheck_detect_s_ = -1.0;
        confirm_hit_count_ = 0;
        last_target_boot_us_ = 0;
        last_target_s_ = -1.0;
    }
    if (state == MissionState::kPress) {
        // 第一次合格接触建立顶压 session；接触丢失后的重新压入不重置累计接触时间。
        if (press_start_s_ < 0.0) {
            press_start_s_ = now_s;
            press_episode_count_ = 1;
            press_recover_count_ = 0;
            press_contact_s_ = 0.0;
            press_contact_run_s_ = 0.0;
        } else {
            ++press_episode_count_;
        }
        press_last_tick_s_ = now_s;
        press_last_contact_s_ = now_s;
        press_reapply_s_ = 0.0;
        press_recover_ = false;
        press_recover_start_s_ = -1.0;
        press_exit_mode_ = false;
    }
    if (state == MissionState::kSearch) {
        visual_altitude_trim_m_ = 0.0;
        visual_lateral_trim_m_ = 0.0;
        rehit_recheck_ = false;
        consecutive_miss_ = 0;
        has_strike_align_u_ref_ = false;
        yaw_cmd_since_align_ = false;
        last_target_boot_us_ = 0;
        last_target_s_ = -1.0;
        yaw_scan_last_s_ = -1.0;
        yaw_scan_accum_rad_ = 0.0;
        yaw_scan_active_ = false;
        yaw_rate_cmd_rps_ = 0.0;
        last_target_seen_s_ = -1.0;
        last_target_u_px_ = 0.0;
        confirm_hit_count_ = 0;
        confirm_hit_times_s_.fill(0.0);
        // 进入搜索段就清掉上一轮的测距原点，避免拿旧板的读数当这一轮基准。
        strike_range_ref_ = -1.0;
    }
}

void MissionController::abort(MissionReason reason, double now_s) {
    reason_ = reason;
    enter(MissionState::kAborted, now_s);
}

void MissionController::returnHome(MissionReason reason, const MissionInput& input) {
    reason_ = reason;
    return_ned_ = takeoff_ned_;
    // 起飞尚未离地就取消时，不再发送升高到返航点的指令。
    enter(input.landed ? MissionState::kLanding : MissionState::kReturnHome, input.now_s);
}

void MissionController::finishMultiHit(const MissionInput& input) {
    // 连续撞击结束：撞后不停桨，沿进场反方向短时后撤，再回起飞点降落。
    // return_ned_ 固定为起飞点，不能取撞后 EKF 位置，否则接触漂移会把返航点带偏。
    return_ned_ = takeoff_ned_;
    Vec3 away = home_ned_ - search_ned_;
    away.z = 0.0;
    const double away_norm = norm(away);
    retreat_dir_ = Vec3{};
    if (away_norm > 1e-6) {
        retreat_dir_ = away / away_norm;
    }
    // 关键：撞后机体常骑在板的上沿/凹槽里，此时直接下发返航点（水平 12 m、
    // 垂直 5.5 m）会让位置环压机头往前冲，一低头就顶回板上，实测原地不动 90 s。
    // 必须先垂直抬升脱离接触，再水平后撤，所以这里复用顶压退出段：
    // 目标点 = 板心沿法向退 press_exit_backoff_m、再抬 press_exit_climb_m。
    const double exit_dir_h = std::hypot(strike_dir_ned_.x, strike_dir_ned_.y);
    const double ex = exit_dir_h > 1e-6 ? strike_dir_ned_.x / exit_dir_h : 1.0;
    const double ey = exit_dir_h > 1e-6 ? strike_dir_ned_.y / exit_dir_h : 0.0;
    // 后撤必须按水平方向走满 press_exit_backoff_m：沿三维法向退 1.2 m 时法向竖直分量
    // 0.887，水平只剩 0.554 m；撞后机体本来就被弹到板外 0.88 m，目标点反而落在机体
    // 东侧，等于命令它往板里飞（实测飘到基地顶上 e=12.57 z=1.366）。
    press_exit_ned_ = strike_ned_ - Vec3{ex * config_.press_exit_backoff_m, ey * config_.press_exit_backoff_m, 0.0};
    press_exit_ned_.z = strike_ned_.z - config_.press_exit_climb_m;
    press_exit_mode_ = true;
    retreat_mode_ = false;
    reason_ = MissionReason::kNone;
    enter(MissionState::kReturnHome, input.now_s);
}

void MissionController::pressReturn(MissionReason reason, const MissionInput& input) {
    reason_ = reason;
    return_ned_ = takeoff_ned_;
    // 顶压结束后用位置目标先退到板外；纯速度后撤在持续接触下会被接触力抵消，
    // 实测会卡在板上直到 return/landing 超时。
    const double exit_dir_h = std::hypot(strike_dir_ned_.x, strike_dir_ned_.y);
    const double ex = exit_dir_h > 1e-6 ? strike_dir_ned_.x / exit_dir_h : 1.0;
    const double ey = exit_dir_h > 1e-6 ? strike_dir_ned_.y / exit_dir_h : 0.0;
    // 后撤必须按水平方向走满 press_exit_backoff_m：沿三维法向退 1.2 m 时法向竖直分量
    // 0.887，水平只剩 0.554 m；撞后机体本来就被弹到板外 0.88 m，目标点反而落在机体
    // 东侧，等于命令它往板里飞（实测飘到基地顶上 e=12.57 z=1.366）。
    press_exit_ned_ = strike_ned_ - Vec3{ex * config_.press_exit_backoff_m, ey * config_.press_exit_backoff_m, 0.0};
    press_exit_ned_.z = strike_ned_.z - config_.press_exit_climb_m;
    press_exit_mode_ = true;
    retreat_mode_ = false;
    enter(MissionState::kReturnHome, input.now_s);
}

bool MissionController::poseUsable(const MissionInput& input) const {
    if (!input.ins.has_position || !input.ins.has_attitude || !fresh(input.now_s, input.pose_time_s, config_.pose_max_age_s) || !finite(input.ins.p) || !finite(input.ins.v)) {
        return false;
    }
    // 下游 GuidanceCmd 使用 float，给相对起飞高度的加减也留出表示范围。
    constexpr double limit = std::numeric_limits<float>::max() / 4.0;
    if (std::abs(input.ins.p.x) > limit || std::abs(input.ins.p.y) > limit || std::abs(input.ins.p.z) > limit) {
        return false;
    }
    double q_norm2 = 0.0;
    for (double q : input.ins.q) {
        q_norm2 += q * q;
    }
    return std::isfinite(q_norm2) && std::abs(q_norm2 - 1.0) <= 0.05;
}

bool MissionController::safeApproach() const {
    return config_.engage_mode == EngageMode::kSafeApproach;
}

double MissionController::estimateTargetRangeM(const guidance::flight::GuidanceTargetSample& target, const char** out_source) const {
    const double r_stereo = (target.has_range && std::isfinite(target.range_m) && target.range_m > 0.0) ? target.range_m : -1.0;
    const double r_bbox = ((safeApproach() || config_.allow_bbox_range) && target.present && std::isfinite(target.w_px) && target.w_px > 5.0 && cam_fx_ > 0.0 && config_.visual_plate_width_m > 0.0)
                              ? (cam_fx_ * config_.visual_plate_width_m / target.w_px)
                              : -1.0;

    // 方案 B+A：双目 ROI 视差（r_stereo）为主，框宽估距（r_bbox）交叉校验并兜底。
    if (r_stereo > 0.0 && r_bbox > 0.0 && (safeApproach() || config_.allow_bbox_range)) {
        const double abs_diff = std::abs(r_stereo - r_bbox);
        const double rel_diff = abs_diff / std::max(r_stereo, r_bbox);
        // 两者严重背离（绝对差 >0.65 m 且相对差 >50%）说明双目可能误匹配到背景/错灯条，拒帧保护。
        if (abs_diff > 0.65 && rel_diff > 0.50) {
            if (out_source != nullptr) *out_source = "mismatch";
            return -1.0;
        }
        if (out_source != nullptr) *out_source = "stereo";
        return r_stereo;
    }
    if (r_stereo > 0.0) {
        if (out_source != nullptr) *out_source = "stereo";
        return r_stereo;
    }
    if (r_bbox > 0.0 && (safeApproach() ? config_.allow_bbox_range : true)) {
        if (out_source != nullptr) *out_source = "bbox";
        return r_bbox;
    }
    if (out_source != nullptr) *out_source = "none";
    return -1.0;
}

bool MissionController::computeTargetLosNed(const MissionInput& input, Vec3& los_ned) const {
    if (!input.ins.has_attitude || !input.target.present || !(cam_fx_ > 0.0) || !(cam_fy_ > 0.0) || !std::isfinite(input.target.u_px) || !std::isfinite(input.target.v_px)) {
        return false;
    }
    // TargetAdapter 已对 (u_px, v_px) 做过反畸变，直接按标定针孔模型构造相机系 RDF 单位射线。
    const double xn = (input.target.u_px - cam_cx_) / cam_fx_;
    const double yn = (input.target.v_px - cam_cy_) / cam_fy_;
    const double n_cam = std::sqrt(xn * xn + yn * yn + 1.0);
    if (!std::isfinite(n_cam) || !(n_cam > 1e-9)) {
        return false;
    }
    const Vec3 d_cam{xn / n_cam, yn / n_cam, 1.0 / n_cam};
    const auto& R = cam_R_body_cam_;
    const Vec3 d_body{R[0] * d_cam.x + R[1] * d_cam.y + R[2] * d_cam.z,
                      R[3] * d_cam.x + R[4] * d_cam.y + R[5] * d_cam.z,
                      R[6] * d_cam.x + R[7] * d_cam.y + R[8] * d_cam.z};
    const Vec3 raw = rotateBodyToNed(input.ins.q, d_body);
    const double n_ned = norm(raw);
    if (!std::isfinite(n_ned) || !(n_ned > 1e-9)) {
        return false;
    }
    los_ned = raw / n_ned;
    return true;
}

bool MissionController::targetGeometryOk(const guidance::flight::GuidanceTargetSample& target) const {
    if (!std::isfinite(target.w_px) || !std::isfinite(target.h_px) || target.w_px <= 0.0 || target.h_px <= 0.0) {
        return false;
    }
    const double max_w = kTargetMaxWidthPx * std::max(1.0, cam_width_ / 640.0);
    const double max_h = kTargetMaxHeightPx * std::max(1.0, cam_height_ / 360.0);
    if (target.w_px < kTargetMinWidthPx || target.w_px > max_w || target.h_px < kTargetMinHeightPx || target.h_px > max_h) {
        return false;
    }
    const double aspect = target.w_px / target.h_px;
    return aspect >= kTargetMinAspect && aspect <= kTargetMaxAspect;
}

bool MissionController::targetUsable(const MissionInput& input) const {
    const auto& target = input.target;
    const double range_m = estimateTargetRangeM(target);
    if (!(fresh(input.now_s, input.target_time_s, config_.target_max_age_s) && target.boot_us > 0 && target.present && std::isfinite(target.conf) && target.conf >= config_.min_target_confidence && target.conf <= 1.0 && (config_.target_class < 0 || target.class_id == config_.target_class) &&
          std::isfinite(target.u_px) && std::isfinite(target.v_px) && std::isfinite(range_m) && range_m > 0.0 && range_m <= config_.target_max_range_m)) {
        return false;
    }
    if (!targetGeometryOk(target)) {
        return false;
    }
    const double u_gate = safeApproach() ? (0.45 * cam_width_) : (kTargetCenterGateUPx * std::max(1.0, cam_width_ / 640.0));
    const double v_gate = safeApproach() ? (0.45 * cam_height_) : (kTargetCenterGateVPx * std::max(1.0, cam_height_ / 360.0));
    if (std::abs(target.u_px - config_.search_yaw_center_u_px) > u_gate || std::abs(target.v_px - cam_cy_) > v_gate) {
        return false;
    }
    return true;
}

bool MissionController::settled(const MissionInput& input, const Vec3& destination) {
    if (norm(input.ins.p - destination) > config_.position_tolerance_m || norm(input.ins.v) > config_.settled_speed_mps) {
        settled_since_s_ = -1.0;
        return false;
    }
    if (settled_since_s_ < 0.0) {
        settled_since_s_ = input.now_s;
    }
    return input.now_s - settled_since_s_ >= config_.settle_time_s;
}

bool MissionController::requestDue(double now_s) {
    if (last_request_s_ >= 0.0 && now_s - last_request_s_ < config_.request_retry_s) {
        return false;
    }
    last_request_s_ = now_s;
    return true;
}

Vec3 MissionController::recoilTargetNed() const {
    // 沿反法向（三维）退 rehit_backoff_m。板法向 (east -0.462, up +0.887) 89% 是竖直的，
    // 所以正确退出方向是"向上为主、稍向西"，不是水平拖 —— 水平拖等于把机臂沿
    // 27.5° 斜面蹭，实测 20261207_192100/191638 两轮 roll 121°/129° 直接翻掉。
    // 注意：这条只是"激光不在板上"时的兜底路径；正常弹跳由 kRecoil 输出里的
    // 激光闭环（rng → 0.30）负责，不看这里的几何点，因为撞板段 EKF z 偏 0.3~0.55 m。
    Vec3 back_dir = strike_dir_ned_;
    const double n = norm(back_dir);
    if (n > 1e-6) {
        back_dir = back_dir / n;
    }
    return Vec3{strike_ned_.x - back_dir.x * config_.rehit_backoff_m + config_.strike_lateral_bias_m,
                strike_ned_.y - back_dir.y * config_.rehit_backoff_m,
                strike_ned_.z - back_dir.z * config_.rehit_backoff_m};
}

bool MissionController::lowVisual() const {
    return config_.engage_mode == EngageMode::kLowVisual;
}

bool MissionController::engageTargetUsable(const MissionInput& input) const {
    if (!targetUsable(input)) {
        return false;
    }
    // 只认 EKF 到板心的几何距离。20261209_203058 在 y=4.63（离板 6.8 m）被一个
    // range=2.95 的假框骗起撞：min(dp, range) 只要有一个小就放行，深度一错就提前
    // 触发。几何距离与检测深度相互独立，这里以几何为准；深度只用于 targetUsable
    // 里的 5 m 合理性门。
    const double dp_board = norm(Vec3{input.ins.p.x - strike_ned_.x, input.ins.p.y - strike_ned_.y, input.ins.p.z - strike_ned_.z});
    return dp_board <= config_.visual_engage_range_m;
}

bool MissionController::updateEngageConfirm(const MissionInput& input) {
    // 低空分支的视觉确认：只要求“框可用 + 置信度达标 + 距离进门限”，
    // 不要求飞机停在搜索点，也不要求 u 落在 search_yaw_deadband 内（那是旧搜索段的门槛）。
    const bool usable = engageTargetUsable(input);
    const double window_s = std::max(config_.target_confirm_window_s, 0.5);
    if (usable) {
        if (input.target.boot_us < last_target_boot_us_ || input.target_time_s < last_target_s_) {
            confirm_hit_count_ = 0;
            last_target_boot_us_ = 0;
            last_target_s_ = -1.0;
        }
        if (input.target.boot_us > last_target_boot_us_ && input.target_time_s >= last_target_s_) {
            last_target_boot_us_ = input.target.boot_us;
            last_target_s_ = input.target_time_s;
            if (visual_recheck_detect_s_ < 0.0) {
                visual_recheck_detect_s_ = input.now_s;
            }
            if (confirm_hit_count_ < kConfirmHitCapacity) {
                confirm_hit_times_s_[confirm_hit_count_++] = input.now_s;
            } else {
                for (unsigned index = 1; index < kConfirmHitCapacity; ++index) {
                    confirm_hit_times_s_[index - 1] = confirm_hit_times_s_[index];
                }
                confirm_hit_times_s_[kConfirmHitCapacity - 1] = input.now_s;
            }
        }
    } else if (last_target_s_ < 0.0 || input.now_s - last_target_s_ > config_.target_lost_timeout_s) {
        confirm_hit_count_ = 0;
    }
    unsigned keep = 0;
    for (unsigned index = 0; index < confirm_hit_count_; ++index) {
        if (input.now_s - confirm_hit_times_s_[index] <= window_s) {
            confirm_hit_times_s_[keep++] = confirm_hit_times_s_[index];
        }
    }
    confirm_hit_count_ = keep;
    return confirm_hit_count_ >= config_.visual_recheck_confirm_frames;
}

Vec3 MissionController::horizontalStrikeDir() const {
    Vec3 dir{strike_dir_ned_.x, strike_dir_ned_.y, 0.0};
    const double n = norm(dir);
    if (n > 1e-6) {
        return dir / n;
    }
    Vec3 fallback{strike_ned_.x - search_ned_.x, strike_ned_.y - search_ned_.y, 0.0};
    const double fn = norm(fallback);
    return fn > 1e-6 ? fallback / fn : Vec3{1.0, 0.0, 0.0};
}

Vec3 MissionController::visualPushNed() const {
    const Vec3 dir = horizontalStrikeDir();
    // 机体前表面在重心前方约 0.177 m：把重心目标放在板心前方
    // visual_front_offset_m，再往板面压 visual_press_depth_m。
    const double back = std::max(0.05, config_.visual_front_offset_m - config_.visual_press_depth_m);
    return Vec3{strike_ned_.x - dir.x * back, strike_ned_.y - dir.y * back, strike_ned_.z - config_.visual_contact_height_bias_m};
}

bool MissionController::visualCenteringVelocity(const MissionInput& input, Vec3& out) const {
    out = Vec3{};
    if (!lowVisual()) {
        return false;
    }
    const double age = input.now_s - input.target_time_s;
    if (!(age >= 0.0 && age <= 0.30)) {
        return false;
    }
    const auto& t = input.target;
    if (!t.present || !std::isfinite(t.u_px) || !std::isfinite(t.v_px) ||
        !std::isfinite(t.conf) || t.conf < config_.min_target_confidence || t.conf > 1.0) {
        return false;
    }
    if (config_.target_class >= 0 && t.class_id != config_.target_class) {
        return false;
    }
    if (!targetGeometryOk(t)) {
        return false;
    }
    const double u_err = t.u_px - config_.search_yaw_center_u_px;
    const double v_ref = has_visual_v_ref_ ? visual_v_ref_px_ : kTargetImageCenterVPx;
    const double v_err = t.v_px - v_ref;
    // u>0：目标在画面右侧，机体应向右（机体系 +y）平移。机体系 +y 在 NED
    // 里是 (-sin yaw, +cos yaw)，yaw=90°(朝东) 时即朝南，正是“画面右侧”。
    const double vy = std::clamp(0.003 * u_err, -0.15, 0.15);
    const double yaw = input.ins.has_attitude ? yawFromQuat(input.ins.q) : 0.0;
    out.x = -vy * std::sin(yaw);
    out.y = vy * std::cos(yaw);
    // v>180：目标在画面下方，机体在上方，应该下降（NED +z）。
    out.z = std::clamp(0.012 * v_err, -0.20, 0.20);
    return true;
}

void MissionController::seedVisualAlignmentFromTrigger(const MissionInput& input) {
    const auto& t = input.target;
    if (!t.present || !std::isfinite(t.u_px) || !std::isfinite(t.v_px)) {
        return;
    }
    // 锁定触发帧的 v 作为“板心在画面里的基准”。低空相机俯仰随机体姿态变，
    // 用绝对 180 会把机体压到板下（20261209_205416 实测 v=288、真值却已在板高）。
    visual_v_ref_px_ = t.v_px;
    has_visual_v_ref_ = true;
    visual_term_range_m_ = -1.0;
    visual_term_seen_s_ = -1.0;
    visual_altitude_trim_m_ = 0.0;
    if (t.has_range && std::isfinite(t.range_m) && t.range_m >= 0.30 && t.range_m <= 2.5) {
        // u 同理换成横向：u>320 板在画面右侧，机体系 +y 向右；当前撞线以 x(北) 为正，
        // yaw≈90° 时机体系右=南=-x，所以取负号。
        const double lat_off = -(t.u_px - config_.search_yaw_center_u_px) * t.range_m / kHorizontalFocalPx;
        visual_lateral_trim_m_ = std::clamp(lat_off, -config_.strike_lateral_trim_limit_m, config_.strike_lateral_trim_limit_m);
    } else {
        visual_lateral_trim_m_ = 0.0;
    }
    std::printf("[MISSION] low_visual seed align v_ref=%.0f rng=%.2f -> z_trim=%+.3f lat=%+.3f\n",
                visual_v_ref_px_, t.range_m, visual_altitude_trim_m_, visual_lateral_trim_m_);
}

bool MissionController::visualTerminalServo(const MissionInput& input, Vec3& cmd) {
    cmd = Vec3{};
    if (!lowVisual()) {
        return false;
    }
    const auto& t = input.target;
    const double age = input.now_s - input.target_time_s;
    const bool fresh = t.present && age >= 0.0 && age <= 0.30 && std::isfinite(t.u_px) && std::isfinite(t.v_px) &&
                       std::isfinite(t.conf) && t.conf >= config_.min_target_confidence && t.conf <= 1.0 &&
                       (config_.target_class < 0 || t.class_id == config_.target_class) && targetGeometryOk(t);
    bool frame_ok = fresh;
    if (fresh) {
        const double r_depth = (t.has_range && std::isfinite(t.range_m) && t.range_m > 0.05 && t.range_m < 1.5) ? t.range_m : -1.0;
        // 深度失效/跳到地面时用框宽反算：r ≈ fx * plate_width / w_px。
        const double r_width = (t.w_px > 8.0) ? (kHorizontalFocalPx * config_.visual_plate_width_m / t.w_px) : -1.0;
        // 深度与框宽差 >0.45 m：这一帧的框多半是板边/部分遮挡（20261209_211529
        // 实测 w 从 199 掉到 47、u 从 302 跳到 198）。整帧作废，保留上一帧的
        // range 滑行，横向也不拿这个假 u 去打舵。
        if (r_depth > 0.0 && r_width > 0.0 && std::abs(r_depth - r_width) > 0.45) {
            frame_ok = false;
        } else {
            double r = r_depth > 0.0 ? r_depth : r_width;
            if (r > 0.0) {
                // 单帧跳变 >0.50 m 先按住，避免深度图在地面/板面之间跳。
                if (visual_term_range_m_ > 0.0 && std::abs(r - visual_term_range_m_) > 0.50 &&
                    input.now_s - visual_term_seen_s_ < 0.30) {
                    r = visual_term_range_m_;
                }
                visual_term_range_m_ = visual_term_range_m_ > 0.0 ? (0.70 * r + 0.30 * visual_term_range_m_) : r;
                visual_term_seen_s_ = input.now_s;
            }
        }
    }
    const double since_seen = input.now_s - visual_term_seen_s_;
    // 只在最后 1.30 m 生效；更远仍交给 standoff/几何进场。
    const double seen_gate = visual_term_range_m_ <= 0.50 ? 1.20 : 0.65;
    if (visual_term_range_m_ <= 0.0 || since_seen > seen_gate || visual_term_range_m_ > 1.30) {
        return false;
    }
    const double r = visual_term_range_m_;
    const Vec3 dir = horizontalStrikeDir();
    // 巡航段进入触发区时可能还带着 1 m/s 的进场速度（20261209_212706：
    // 触发瞬间 v=+1.06，末段给 0.18 前向等于继续加速，机体直接冲过板面撞到基座）。
    // 用 EKF 的沿撞线闭合速度先刹车，再交给 range 前向伺服。
    const double closing = input.ins.v.x * dir.x + input.ins.v.y * dir.y;
    double v_fwd = 0.0;
    if (r > 0.16) {
        v_fwd = std::clamp(0.45 * (r - 0.12), 0.04, 0.18);
    } else {
        // 已经贴到 0.16 内：保持 0.10 前推，让前表面压上板；接触后由 tick 收口。
        v_fwd = 0.10;
    }
    if (closing > 0.35 && r > 0.25) {
        v_fwd = 0.0;
    } else if (closing > 0.20 && r > 0.25) {
        v_fwd = std::min(v_fwd, 0.10);
    }
    if (!fresh && r > 0.50) {
        // 视觉短暂丢失但还在 0.50 m 外：降速滑行，给检测恢复留时间；
        // 不再直接退回 standoff（低空 standoff 在板上方 0.40 m，会把已经
        // 到板高的机体重新拉高，20261209_211529 就是这样从 p.z=0.47 掉到 0.15）。
        v_fwd = std::min(v_fwd, 0.10);
    } else if (!fresh && r <= 0.50) {
        // 贴板最后 0.30 m 目标框会从画面下沿消失，不能停：按最后 range 盲推，
        // 由接触 watcher 收口。20261209_212706 在 r=0.42 丢目标后零速，
        // 停在板前 0.13 m，白等 1.5 s 判 miss。
        v_fwd = 0.14;
    }
    cmd.x = dir.x * v_fwd;
    cmd.y = dir.y * v_fwd;
    cmd.z = 0.0;
    Vec3 vis{};
    if (frame_ok && visualCenteringVelocity(input, vis)) {
        cmd.x += vis.x;
        cmd.y += vis.y;
    }
    // 垂向：用当前 range 对应的“板心像面高度” targetVCenterPx(r) 闭环。
    // 不能用触发帧 v_ref 死锁：v_ref 是触发高度在画面里的位置，range 变小后
    // 同样的世界高度会让 v 迅速增大（211945 从 299 涨到 332，板从画面下沿消失）。
    // 也不能用绝对 180：相机有俯仰，180 会把机体压到板下。
    // 高度基准改为“板心相对平台精确值”后，末段从 1.30 m 就开始用画面 v 收敛，
    // 不再等 r<0.85：213321 触发了但 r=0.89 时垂向被门限锁死，机体一直在板上方
    // 0.28 m，最后丢目标。远段给小 cap（0.06），避免 212230 的 0.20 m/s 翻车。
    if (frame_ok && r <= 1.30) {
        const double v_target = targetVCenterPx(r, config_.camera_height_above_body_m);
        double down_cap = 0.06;
        if (r < 0.85) {
            down_cap = 0.08;
        }
        if (r < 0.60) {
            down_cap = 0.12;
        }
        cmd.z = std::clamp(0.006 * (t.v_px - v_target), -0.08, down_cap);
        // 画面 v 已经把板心对到目标像面高度：记下此刻的 EKF p.z 作为本轮实测板高，
        // 供 Recoil 复检点和 Search 保持点使用。±10 px 对应约 ±1.5 cm（r≈0.8 m）。
        if (std::abs(t.v_px - v_target) <= 10.0) {
            visual_plate_z_ned_ = input.ins.p.z;
            has_visual_plate_z_ = true;
        }
    }
    static double last_diag_s = -1.0;
    if (input.now_s - last_diag_s >= 0.25) {
        last_diag_s = input.now_s;
        std::printf("[TERM] p=(%+.2f,%+.2f,%+.2f) r=%.2f raw=%.2f w=%.0f v_ref=%.0f tgt=(%.0f,%.0f) v_cmd=(%+.2f,%+.2f,%+.2f) rng=%.2f t=%.2f\n",
                    input.ins.p.x, input.ins.p.y, input.ins.p.z, r,
                    t.has_range ? t.range_m : -1.0, t.w_px, visual_v_ref_px_, t.u_px, t.v_px, cmd.x, cmd.y, cmd.z,
                    input.ins.range_down_m, input.now_s - started_s_);
    }
    return true;
}

Vec3 MissionController::visualRecheckNed() const {
    const Vec3 dir = horizontalStrikeDir();
    // 复检点固定在板心高度、板前 visual_recheck_backoff_m；不跟法向抬升，
    // 否则相机被抬到板顶上方，复检必然 target=off（旧 recoil 的实测教训）。
    // 高度优先用末段画面 v 实测到的板高（visual_plate_z_ned_）；
    // 没有实测值时退回配置的标称 strike_ned_.z。20261209_214155：标称 0.545、
    // 画面到板时 EKF p.z=1.22，按标称复检会把机体抬回 0.5 m 以上，复检必丢目标。
    const double plate_z = has_visual_plate_z_ ? visual_plate_z_ned_ : strike_ned_.z;
    return Vec3{strike_ned_.x - dir.x * config_.visual_recheck_backoff_m, strike_ned_.y - dir.y * config_.visual_recheck_backoff_m, plate_z};
}

MissionOutput MissionController::tick(const MissionInput& input) {
    const auto previous = state_;
    if (terminal(state_)) {
        return output(input, previous);
    }
    if (!std::isfinite(input.now_s) || input.now_s < 0.0 || input.now_s < last_tick_s_) {
        abort(MissionReason::kInvalidTime, last_tick_s_);
        return output(input, previous);
    }
    const double tick_gap_s = last_tick_s_ < 0.0 ? 0.0 : input.now_s - last_tick_s_;
    last_tick_s_ = input.now_s;
    if (tick_gap_s > config_.pose_max_age_s) {
        // 长时间没有调度不能算作持续稳定或连续看到目标。
        settled_since_s_ = -1.0;
        confirmed_frames_ = 0;
    }
    if (state_ == MissionState::kIdle) {
        if (input.start_requested && !input.manual_takeover && !input.return_requested) {
            started_s_ = input.now_s;
            enter(MissionState::kPreflight, input.now_s);
        }
        return output(input, previous);
    }
    if (input.manual_takeover) {
        abort(MissionReason::kManualTakeover, input.now_s);
        return output(input, previous);
    }
    // Preflight 等待数据就绪；其后丢失链路/定位则释放控制权，交飞控处理。
    if (state_ != MissionState::kPreflight) {
        if (!input.fcu_connected) {
            abort(MissionReason::kLinkLost, input.now_s);
        } else if (input.command_failed) {
            abort(MissionReason::kCommandFailed, input.now_s);
        } else if (state_ != MissionState::kLanding && !poseUsable(input)) {
            // 起飞/巡航初始阶段 VIO 常有 1~2 s 冷启动抖动；给 4 s 恢复窗口，
            // 一直不恢复才放弃，避免偶发启动抖动直接把整轮任务判死。
            if (pose_invalid_since_s_ < 0.0) {
                pose_invalid_since_s_ = input.now_s;
            }
            // 末段撞板只有 1~2 s，姿态/位置时间戳偶尔会因 DDS 抖动被判 stale；
            // 此时已经贴近目标，继续按最后一条有效指令压进去，不能把撞板窗口掐断。
            const bool post_strike_return = strike_confirmed_ && (state_ == MissionState::kReturnHome || state_ == MissionState::kLanding);
            const bool pose_recovery_grace = input.now_s - pose_invalid_since_s_ < 4.0;
            if (state_ != MissionState::kStrike && state_ != MissionState::kPress && state_ != MissionState::kRecoil && !post_strike_return && !pose_recovery_grace) {
                abort(MissionReason::kPoseInvalid, input.now_s);
            }
        } else if ((airborneStage(state_) && !input.armed) || (state_ == MissionState::kOffboard && input.armed)) {
            abort(MissionReason::kUnexpectedDisarm, input.now_s);
        } else if ((airborneStage(state_) || state_ == MissionState::kArming) && !input.offboard) {
            abort(MissionReason::kOffboardLost, input.now_s);
        }
        if (poseUsable(input)) {
            pose_invalid_since_s_ = -1.0;
        }
        if (terminal(state_)) {
            return output(input, previous);
        }
    }
    if (input.return_requested && state_ != MissionState::kReturnHome && state_ != MissionState::kLanding) {
        if (airborneStage(state_)) {
            returnHome(MissionReason::kOperatorReturn, input);
        } else {
            abort(MissionReason::kOperatorReturn, input.now_s);
        }
        return output(input, previous);
    }
    if (input.now_s - started_s_ >= config_.mission_timeout_s && state_ != MissionState::kReturnHome && state_ != MissionState::kLanding) {
        if (airborneStage(state_)) {
            returnHome(MissionReason::kMissionTimeout, input);
        } else {
            abort(MissionReason::kMissionTimeout, input.now_s);
        }
        return output(input, previous);
    }
    if (input.strike_confirmed && state_ != MissionState::kStrike && state_ != MissionState::kPress && state_ != MissionState::kRecoil && state_ != MissionState::kLanding && airborneStage(state_)) {
        if (state_ == MissionState::kReturnHome && strike_attempted_) {
            // Strike 超时/目标丢失后刚进入返航才收到 turret 接触：仍算同一次视觉撞击。
            strike_confirmed_ = true;
            reason_ = MissionReason::kNone;
            // 不在这里提前返回，让 ReturnHome 本拍继续执行后撤/位置闭环。
        } else if (strike_attempted_ && state_ == MissionState::kSearch) {
            // 已经进入过视觉 Strike，只是撞板确认比“目标丢失”晚到一点。
            // 这仍是同一次视觉制导撞击，不能把它降级成 early_contact。
            strike_confirmed_ = true;
            reason_ = MissionReason::kNone;
            return_ned_ = takeoff_ned_;
            retreat_mode_ = false;
            enter(MissionState::kReturnHome, input.now_s);
            return output(input, previous);
        } else if (state_ == MissionState::kReturnHome) {
            // 早接触已经进入返航，重复的接触事件不再重置返航计时。
        } else {
            // 还没进入 Strike 就接触目标，说明搜索/巡航段已经撞上，不是视觉撞板。
            // 立即回起飞点，避免继续扫描叠加损伤；只有 turret contact watcher 会写主文件。
            returnHome(MissionReason::kEarlyContact, input);
            return output(input, previous);
        }
    }

    const double elapsed_s = input.now_s - entered_s_;
    switch (state_) {
        case MissionState::kPreflight:
            if (input.fcu_connected && input.preflight_ready && !input.command_failed && !input.armed && input.landed && poseUsable(input) && norm(input.ins.v) <= config_.settled_speed_mps) {
                home_ned_ = input.ins.p;
                takeoff_ned_ = home_ned_;
                takeoff_ned_.z -= config_.takeoff_height_m;
                const double approach_altitude_m = config_.search_altitude_m == 0.0 ? config_.takeoff_height_m : config_.search_altitude_m;
                search_ned_ = home_ned_;
                search_ned_.x += config_.search_north_m;
                search_ned_.y += config_.search_east_m;
                search_ned_.z = home_ned_.z - approach_altitude_m;
                const double strike_altitude_m = config_.strike_altitude_m == 0.0 ? approach_altitude_m : config_.strike_altitude_m;
                strike_ned_ = home_ned_;
                strike_ned_.x += config_.strike_north_m;
                strike_ned_.y += config_.strike_east_m;
                strike_ned_.z = home_ned_.z - strike_altitude_m;
                const Vec3 fallback_dir = strike_ned_ - search_ned_;
                const double fallback_norm = norm(Vec3{fallback_dir.x, fallback_dir.y, 0.0});
                strike_push_ned_ = strike_ned_;
                strike_standoff_ned_ = strike_ned_;
                strike_dir_ned_ = Vec3{};
                Vec3 approach_dir{config_.strike_normal_north_m, config_.strike_normal_east_m, config_.strike_normal_down_m};
                const double approach_norm = norm(approach_dir);
                if (approach_norm > 1e-6) {
                    // 已知板内法向：正对板面进场，避免从搜索点斜切造成侧撞滑走。
                    // 基地中央板是倾斜板，down 分量让 standoff/push 也沿三维法向。
                    strike_dir_ned_ = approach_dir / approach_norm;
                } else if (fallback_norm > 1e-6) {
                    // 兼容旧配置：没有法向时仍用“搜索点→板中心”。
                    strike_dir_ned_ = Vec3{fallback_dir.x / fallback_norm, fallback_dir.y / fallback_norm, 0.0};
                }
                if (norm(strike_dir_ned_) > 1e-6) {
                    // 机头前表面在重心前方约 0.177 m。原先把重心目标放在板面之后 0.02 m，
                    // 等于机头插进板里 0.197 m，整个前半机身越过板面落到基地斜面上，
                    // 之后就物理嵌进结构里出不来（实测命中后 95 s 位移为 0）。
                    // 重心停在板面外侧 0.14 m：机头只压进约 0.04 m，机身留在板外。
                    strike_push_ned_.x -= strike_dir_ned_.x * 0.14;
                    strike_push_ned_.y -= strike_dir_ned_.y * 0.14;
                    strike_push_ned_.z -= strike_dir_ned_.z * 0.14;
                    // 进场点放回法向线上：at_standoff 判据用的是"板面内误差"，只在进场点
                    // 落在法向线时才有意义（改成水平进场后 ip_err 恒为 0.90，永远锁不住）。
                    // 但 standoff 距离从 0.80 缩到 0.45：沿 27.5° 斜法向的竖直分量随之从
                    // 0.71 m 降到 0.40 m，俯冲段不再整个人穿过板上沿（1.141 m）去勾上沿。
                    strike_standoff_ned_.x -= strike_dir_ned_.x * config_.strike_standoff_m;
                    strike_standoff_ned_.y -= strike_dir_ned_.y * config_.strike_standoff_m;
                    strike_standoff_ned_.z -= strike_dir_ned_.z * config_.strike_standoff_m;
                }
                // 撞板段锁定偏航 = 板内法向的水平投影方向（NED yaw：北 0、顺时针正）。
                // 之前 Strike/Recoil 完全不下发 yaw（通信层统一忽略），接触力矩把机头
                // 推走 7°~15°，滑橇单侧擦板又反过来放大偏航，形成正反馈。
                // 纯竖直板（水平法向≈0）没有唯一朝向，保持不锁定。
                const double dir_horizontal_m = std::hypot(strike_dir_ned_.x, strike_dir_ned_.y);
                strike_yaw_valid_ = dir_horizontal_m > 1e-3;
                strike_yaw_ref_rad_ = strike_yaw_valid_ ? std::atan2(strike_dir_ned_.y, strike_dir_ned_.x) : 0.0;
                // 先在同一点位爬高巡航，再垂直下降到搜索高度，避免低空斜穿场地。
                // kLowVisual 反过来：巡航点本身就是板心高度的进场点，起飞后一边前飞
                // 一边下降到板高，不经过 4.4 m 高空再垂直下落。
                cruise_ned_ = search_ned_;
                if (!lowVisual()) {
                    cruise_ned_.z = takeoff_ned_.z;
                } else {
                    std::printf("[MISSION] low_visual: cruise -> approach (%.2f,%.2f,%.2f) takeoff_z=%.2f\n", cruise_ned_.x, cruise_ned_.y, cruise_ned_.z, takeoff_ned_.z);
                }
                return_ned_ = takeoff_ned_;
                std::printf("[MISSION] home=(%.2f,%.2f,%.2f) takeoff_z=%.2f search_z=%.2f\n", home_ned_.x, home_ned_.y, home_ned_.z, takeoff_ned_.z, search_ned_.z);
                have_home_ = true;
                enter(MissionState::kOffboard, input.now_s);
            } else if (elapsed_s >= config_.preflight_timeout_s) {
                abort(MissionReason::kPreflightTimeout, input.now_s);
            }
            break;
        case MissionState::kOffboard:
            if (input.offboard && input.offboard_stream_ready) {
                enter(MissionState::kArming, input.now_s);
            } else if (elapsed_s >= config_.setup_timeout_s) {
                abort(MissionReason::kStageTimeout, input.now_s);
            }
            break;
        case MissionState::kArming:
            if (input.armed) {
                enter(MissionState::kTakeoff, input.now_s);
            } else if (elapsed_s >= config_.setup_timeout_s) {
                abort(MissionReason::kStageTimeout, input.now_s);
            }
            break;
        case MissionState::kTakeoff:
            if (!input.landed && settled(input, takeoff_ned_)) {
                if (norm(cruise_ned_ - takeoff_ned_) > 0.05) {
                    enter(MissionState::kCruise, input.now_s);
                } else {
                    enter(MissionState::kSearch, input.now_s);
                }
            } else if (elapsed_s >= config_.takeoff_timeout_s) {
                returnHome(MissionReason::kStageTimeout, input);
            }
            break;
        case MissionState::kCruise:
            // kLowVisual：不等到点、不等机头居中，只要框可用且置信度/距离达标就起撞。
            // 这是“看到就打”的核心入口；巡航点本身就是板心高度的进场点。
            if (lowVisual() && input.guidance_ready && updateEngageConfirm(input)) {
                std::printf("[MISSION] low_visual trigger in cruise p=(%.2f,%.2f,%.2f) u=%.0f v=%.0f conf=%.2f rng=%.2f t=%.2f\n",
                            input.ins.p.x, input.ins.p.y, input.ins.p.z, input.target.u_px, input.target.v_px,
                            input.target.conf, input.target.range_m, input.now_s - started_s_);
                seedVisualAlignmentFromTrigger(input);
                enter(MissionState::kStrike, input.now_s);
            } else if (settled(input, cruise_ned_)) {
                enter(MissionState::kSearch, input.now_s);
            } else if (elapsed_s >= config_.cruise_timeout_s) {
                returnHome(MissionReason::kStageTimeout, input);
            }
            break;
        case MissionState::kSearch: {
            if (lowVisual()) {
                // 低空分支的搜索只做“重捕”：不再原地开环扫掠，也不再要求停在搜索点才确认。
                // 机头由 output() 用绝对角指向板心，视觉一恢复就起撞。
                yaw_scan_active_ = false;
                yaw_rate_cmd_rps_ = 0.0;
                const double low_window_left_s = config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0
                                                     ? config_.multi_hit_window_s - (input.now_s - first_hit_s_)
                                                     : -1.0;
                if (config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0 && low_window_left_s < kMultiHitLastCycleMarginS) {
                    finishMultiHit(input);
                    break;
                }
                {
                    static double low_search_diag_s = -1.0;
                    if (input.now_s - low_search_diag_s >= 1.0) {
                        low_search_diag_s = input.now_s;
                        const Vec3 dp = input.ins.p - search_ned_;
                        const double yaw_now_deg = input.ins.has_attitude ? yawFromQuat(input.ins.q) * 57.29577951308232 : 0.0;
                        const Vec3 to_target{strike_ned_.x - input.ins.p.x, strike_ned_.y - input.ins.p.y, 0.0};
                        const double yaw_err_deg = input.ins.has_attitude ? wrapPi(std::atan2(to_target.y, to_target.x) - yawFromQuat(input.ins.q)) * 57.29577951308232 : 0.0;
                        std::printf("[SEARCH] low dp=%.2f seen=%d usable=%d u=%.0f v=%.0f conf=%.2f rng=%.2f yaw=%+.1f yaw_err=%+.0f t=%.2f\n",
                                    norm(dp), input.target.present ? 1 : 0, engageTargetUsable(input) ? 1 : 0, input.target.u_px, input.target.v_px,
                                    input.target.conf, input.target.range_m, yaw_now_deg, yaw_err_deg, input.now_s - started_s_);
                    }
                }
                if (input.guidance_ready && updateEngageConfirm(input)) {
                    std::printf("[MISSION] low_visual trigger in search p=(%.2f,%.2f,%.2f) u=%.0f v=%.0f conf=%.2f rng=%.2f t=%.2f\n",
                                input.ins.p.x, input.ins.p.y, input.ins.p.z, input.target.u_px, input.target.v_px,
                                input.target.conf, input.target.range_m, input.now_s - started_s_);
                    seedVisualAlignmentFromTrigger(input);
                    enter(MissionState::kStrike, input.now_s);
                } else if (elapsed_s >= config_.search_timeout_s) {
                    returnHome(MissionReason::kSearchTimeout, input);
                }
                break;
            }
            // 目标在高空巡航段就可能被看到；必须先降到进场点并稳定，才允许确认撞板，
            // 否则会从巡航高度直接切 Strike，飞过前哨站顶部后才下沉。
            const double arrival_tolerance = std::max(config_.position_tolerance_m, 0.35);
            // 垂直速度门限原为硬编码 0.03 m/s。PX4 EKF 悬停时 vz 噪声通常在 0.05~0.09，
            // 会把"已到点且悬停稳定"的拍次长期判成未到点：既不转机头也不扫描，
            // ROI 一直投到画面外（u≈700），整场 detected=0，30 s 后 search_timeout。
            // 到点本身由三维距离 dp<=0.35 保证（巡航高度与搜索高度差约 5 m，
            // 不可能在下降途中满足），这里只拦"仍在明显下沉/爬升"，放宽到与水平同量级。
            //
            // 2026-12-07：竖直判据改成"高度误差 或 vz"二选一。低空搜索点（板高附近，
            // AGL<1.5 m）悬停时 EKF 的 vz 长期读到 0.18~0.20 —— 那是下视测距融合带来的
            // 速度噪声，而高度误差其实只有 1~2 cm。用纯 vz 卡会把"已经停稳"判成没到点，
            // 机子既不转机头也不扫描，search_timeout 空耗。水平方向仍要求真正停稳，
            // 下降途中 |dp.z|≈5 m，两个竖直条件都不满足，不会误触发。
            const Vec3 dp_search = input.ins.p - search_ned_;
            const double v_xy = std::hypot(input.ins.v.x, input.ins.v.y);
            const bool at_search_point = norm(dp_search) <= arrival_tolerance && v_xy <= config_.settled_speed_mps && (std::abs(dp_search.z) <= 0.06 || std::abs(input.ins.v.z) <= 0.10);
            if (config_.target_mode == TargetMode::kKnownPose) {
                // 已知位姿目标：不等待 YOLO/ROI，到点并稳定后直接进入 strike。
                yaw_scan_active_ = false;
                yaw_rate_cmd_rps_ = 0.0;
                if (at_search_point && elapsed_s >= config_.settle_time_s) {
                    enter(MissionState::kStrike, input.now_s);
                } else if (elapsed_s >= config_.search_timeout_s) {
                    returnHome(MissionReason::kSearchTimeout, input);
                }
                break;
            }
            const bool target_seen = fresh(input.now_s, input.target_time_s, config_.target_max_age_s) && input.target.present && std::isfinite(input.target.u_px) && std::isfinite(input.target.v_px) && std::isfinite(input.target.conf) && input.target.conf >= config_.min_target_confidence &&
                                     input.target.conf <= 1.0 && (config_.target_class < 0 || input.target.class_id == config_.target_class) && targetGeometryOk(input.target);
            const bool target_centered = targetUsable(input) && std::abs(input.target.u_px - config_.search_yaw_center_u_px) <= config_.search_yaw_deadband_px;

            if (at_search_point && target_seen) {
                last_target_seen_s_ = input.now_s;
                last_target_u_px_ = input.target.u_px;
            }
            const bool candidate_hold_enabled = config_.search_yaw_candidate_hold_s > 0.0;
            const bool candidate_hold = candidate_hold_enabled && at_search_point && last_target_seen_s_ >= 0.0 && input.now_s - last_target_seen_s_ <= config_.search_yaw_candidate_hold_s;

            // 诊断：search 阶段每秒输出一次到点判据与目标可见性。
            // 用于定位"整场 detected=0"到底是没到点、没对准，还是 ROI/检测失效。
            {
                static double last_search_diag_s = -1.0;
                if (input.now_s - last_search_diag_s >= 1.0) {
                    last_search_diag_s = input.now_s;
                    const Vec3 dp = input.ins.p - search_ned_;
                    double yaw_err_deg = 0.0;
                    if (input.ins.has_attitude) {
                        const Vec3 to_target{strike_ned_.x - input.ins.p.x, strike_ned_.y - input.ins.p.y, 0.0};
                        yaw_err_deg = wrapPi(std::atan2(to_target.y, to_target.x) - yawFromQuat(input.ins.q)) * 57.29577951308232;
                    }
                    // u 必须打出来：判定"目标居中没有"全靠 u 与 search_yaw_center_u_px 的差，
                    // 而 20261209 那次的 16.2° 常值航向偏置就是 u 中心写成 455（真实主点 320）
                    // 引起的，日志里却看不到 u，只能从 yaw_err 反推。现在直接可见。
                    const bool u_ok = std::isfinite(input.target.u_px);
                    char u_buf[16] = "-";
                    if (u_ok) {
                        std::snprintf(u_buf, sizeof(u_buf), "%d", static_cast<int>(input.target.u_px));
                    }
                    std::printf("[SEARCH] dp=%.2f |v|=%.3f |vz|=%.3f at_point=%d seen=%d centered=%d yaw_err=%.0f u=%s du=%.0f has_att=%d\n", norm(dp), norm(input.ins.v), std::abs(input.ins.v.z), at_search_point ? 1 : 0, target_seen ? 1 : 0,
                                target_centered ? 1 : 0, yaw_err_deg, u_buf,
                                u_ok ? input.target.u_px - config_.search_yaw_center_u_px : 0.0,
                                input.ins.has_attitude ? 1 : 0);
                }
            }

            yaw_scan_active_ = false;
            yaw_rate_cmd_rps_ = 0.0;
            if (at_search_point) {
                const double dt = yaw_scan_last_s_ >= 0.0 ? std::max(0.0, std::min(input.now_s - yaw_scan_last_s_, 0.2)) : 0.0;
                yaw_scan_last_s_ = input.now_s;
                if (target_seen) {
                    const double error_px = input.target.u_px - config_.search_yaw_center_u_px;
                    yaw_scan_dir_ = error_px >= 0.0 ? 1.0 : -1.0;
                    if (std::abs(error_px) > config_.search_yaw_deadband_px) {
                        // 看到目标后降低转速，给检测和确认留出时间，避免冲过目标。
                        const double max_rate = config_.search_yaw_candidate_rate_rps > 0.0 ? config_.search_yaw_candidate_rate_rps : config_.search_yaw_rate_rps;
                        yaw_rate_cmd_rps_ = std::clamp(config_.search_yaw_gain_rps_per_px * error_px, -max_rate, max_rate);
                        yaw_scan_active_ = true;
                    } else {
                        yaw_scan_accum_rad_ = 0.0;
                        // 目标已在死区内：若启用了候选保持，则持续下发 yaw=0 锁住机头；
                        // 否则沿用原来的位置保持路径。
                        yaw_scan_active_ = candidate_hold_enabled;
                    }
                } else if (candidate_hold) {
                    // 刚看到过目标但这一帧漏检：先停扫保持 0.5 s，不要立刻开环转走。
                    yaw_scan_accum_rad_ = 0.0;
                    yaw_scan_active_ = true;
                } else {
                    // 视觉模式先用已知几何把机头转到板的方向：ROI 先验要求目标落在
                    // 画面内才会发布，机头偏 30° 以上时 ROI 直接 out-of-image，
                    // 检测只能在整帧里找 0.135 m 的小板，几乎必然 search_timeout。
                    // 真机 safe_approach 未配置已知板位姿时（strike_ned_≈当前位置），跳过指向已知点，直接原地小幅扫描。
                    const Vec3 to_target{strike_ned_.x - input.ins.p.x, strike_ned_.y - input.ins.p.y, 0.0};
                    const bool have_known_direction = !safeApproach() || std::hypot(to_target.x, to_target.y) > 0.30;
                    const double geom_yaw = std::atan2(to_target.y, to_target.x);
                    const double yaw_error = wrapPi(geom_yaw - yawFromQuat(input.ins.q));
                    if (have_known_direction && input.ins.has_attitude && std::abs(yaw_error) > 0.10) {
                        yaw_rate_cmd_rps_ = std::clamp(1.4 * yaw_error, -config_.search_yaw_rate_rps, config_.search_yaw_rate_rps);
                        yaw_scan_active_ = true;
                        yaw_scan_accum_rad_ = 0.0;
                    } else {
                        // 已经大致指向板：再按原逻辑原地来回扫，覆盖投影/标定误差。
                        yaw_scan_accum_rad_ += yaw_scan_dir_ * config_.search_yaw_rate_rps * dt;
                        if (std::abs(yaw_scan_accum_rad_) >= config_.search_yaw_sweep_rad) {
                            yaw_scan_dir_ = -yaw_scan_dir_;
                            yaw_scan_accum_rad_ = 0.0;
                        }
                        yaw_rate_cmd_rps_ = yaw_scan_dir_ * config_.search_yaw_rate_rps;
                        yaw_scan_active_ = true;
                    }
                }
            } else {
                yaw_scan_last_s_ = -1.0;
                yaw_scan_accum_rad_ = 0.0;
            }

            if (config_.target_confirm_window_s > 0.0) {
                // 滑动窗口确认：允许检测短暂丢帧，只要窗口内累计到足够命中就进入撞板。
                unsigned keep = 0;
                for (unsigned index = 0; index < confirm_hit_count_; ++index) {
                    if (input.now_s - confirm_hit_times_s_[index] <= config_.target_confirm_window_s) {
                        confirm_hit_times_s_[keep++] = confirm_hit_times_s_[index];
                    }
                }
                confirm_hit_count_ = keep;
                if (at_search_point && input.guidance_ready && targetUsable(input) && target_centered) {
                    if (input.target.boot_us < last_target_boot_us_ || input.target_time_s < last_target_s_) {
                        confirm_hit_count_ = 0;
                        last_target_boot_us_ = 0;
                        last_target_s_ = -1.0;
                    } else if (input.target.boot_us > last_target_boot_us_ && input.target_time_s >= last_target_s_) {
                        last_target_boot_us_ = input.target.boot_us;
                        last_target_s_ = input.target_time_s;
                        if (confirm_hit_count_ < kConfirmHitCapacity) {
                            confirm_hit_times_s_[confirm_hit_count_++] = input.now_s;
                        } else {
                            for (unsigned index = 1; index < kConfirmHitCapacity; ++index) {
                                confirm_hit_times_s_[index - 1] = confirm_hit_times_s_[index];
                            }
                            confirm_hit_times_s_[kConfirmHitCapacity - 1] = input.now_s;
                        }
                    }
                }
                confirmed_frames_ = confirm_hit_count_;
            } else if (!at_search_point || !targetUsable(input) || !target_centered || !input.guidance_ready) {
                confirmed_frames_ = 0;
            } else if (input.target.boot_us > last_target_boot_us_ && input.target_time_s >= last_target_s_) {
                if (last_target_s_ >= 0.0 && input.target_time_s - last_target_s_ > config_.target_max_age_s) {
                    confirmed_frames_ = 0;
                }
                last_target_boot_us_ = input.target.boot_us;
                last_target_s_ = input.target_time_s;
                ++confirmed_frames_;
            } else if (input.target.boot_us < last_target_boot_us_ || input.target_time_s < last_target_s_) {
                // 检测时钟回退不能沿用上一段确认计数。
                confirmed_frames_ = 0;
            }
            if (confirmed_frames_ >= config_.target_confirm_frames) {
                if (input.target.has_range && std::isfinite(input.target.range_m) && input.target.range_m > 0.0) {
                    last_target_range_m_ = input.target.range_m;
                }
                enter(MissionState::kStrike, input.now_s);
            } else if (elapsed_s >= config_.search_timeout_s) {
                returnHome(MissionReason::kSearchTimeout, input);
            }
            break;
        }
        case MissionState::kStrike:
            if (safeApproach()) {
                if (elapsed_s >= config_.strike_timeout_s) {
                    std::printf("[APPROACH] 接近阶段超时 (%.1fs)，安全返航\n", elapsed_s);
                    returnHome(MissionReason::kStrikeTimeout, input);
                    break;
                }
                const double dt = approach_last_tick_s_ >= 0.0 ? std::clamp(input.now_s - approach_last_tick_s_, 0.0, 0.2) : 0.0;
                approach_last_tick_s_ = input.now_s;
                const bool usable = targetUsable(input);
                Vec3 los_ned{};
                if (usable && computeTargetLosNed(input, los_ned)) {
                    const double r_raw = estimateTargetRangeM(input.target);
                    if (r_raw > 0.0) {
                        const bool is_new_frame = input.target.boot_us > approach_last_target_boot_us_;
                        if (is_new_frame || approach_range_filt_m_ <= 0.0) {
                            approach_last_target_boot_us_ = input.target.boot_us;
                            double r_accept = r_raw;
                            // 只滤除单帧孤立毛刺（>0.8 m）：若连续 2 帧一致确认新距离（或变近），必须立即接受，绝不锁死旧值。
                            if (approach_range_filt_m_ > 0.0 && std::abs(r_raw - approach_range_filt_m_) > 0.80) {
                                ++approach_jump_count_;
                                if (approach_jump_count_ < 2) {
                                    r_accept = approach_range_filt_m_;
                                } else {
                                    approach_range_filt_m_ = r_raw;
                                    approach_jump_count_ = 0;
                                }
                            } else {
                                approach_jump_count_ = 0;
                            }
                            approach_range_filt_m_ = approach_range_filt_m_ > 0.0 ? (0.30 * r_accept + 0.70 * approach_range_filt_m_) : r_accept;
                        }
                        approach_last_seen_s_ = input.target_time_s >= 0.0 ? input.target_time_s : input.now_s;
                        has_approach_hold_ = false;

                        const double h_norm = std::hypot(los_ned.x, los_ned.y);
                        const double r_horiz = approach_range_filt_m_ * h_norm;
                        const double err_r = r_horiz - config_.approach_standoff_m;
                        const double v_xy = std::hypot(input.ins.v.x, input.ins.v.y);
                        if (std::abs(err_r) <= config_.approach_tolerance_m && v_xy <= 0.25) {
                            approach_hover_elapsed_s_ += dt;
                        } else if (std::abs(err_r) > config_.approach_tolerance_m + 0.15) {
                            approach_hover_elapsed_s_ = 0.0;
                        }
                        if (approach_hover_elapsed_s_ >= config_.approach_hover_s) {
                            std::printf("[APPROACH] 安全悬停达标 (%.1f/%.1fs, r_h=%.2fm, standoff=%.2fm) -> 返航降落\n",
                                        approach_hover_elapsed_s_, config_.approach_hover_s, r_horiz, config_.approach_standoff_m);
                            returnHome(MissionReason::kNone, input);
                            break;
                        }
                    }
                } else {
                    if (!has_approach_hold_) {
                        approach_hold_ned_ = input.ins.p;
                        has_approach_hold_ = true;
                    }
                    const double lost_ref_s = approach_last_seen_s_ >= 0.0 ? approach_last_seen_s_ : entered_s_;
                    if (input.now_s - lost_ref_s >= config_.target_lost_timeout_s) {
                        std::printf("[APPROACH] 目标丢失 %.2fs，退回搜索\n", input.now_s - lost_ref_s);
                        enter(MissionState::kSearch, input.now_s);
                        break;
                    }
                }
                break;
            }
            if (lowVisual() && targetUsable(input)) {
                // 低空分支的横向修正只在复检点做一次性测量（见 kRecoil），
                // 压入全程保持纯几何：近板时框中心/深度都会被斜面遮挡带偏，
                // v 误差在 0.5 m 处就能积到 47 mm（20261209_202531 实测 alt=+0.047），
                // 正好把撞点压到板心以下。这里只留诊断，不再改 trim。
                const double u_error_px = input.target.u_px - (config_.search_yaw_center_u_px + config_.strike_align_u_offset_px);
                const double range_for_v = input.target.has_range && std::isfinite(input.target.range_m) && input.target.range_m > 0.1 ? input.target.range_m : last_target_range_m_;
                const double v_error_px = input.target.v_px - targetVCenterPx(range_for_v, config_.camera_height_above_body_m);
                const double yaw_err_rad = (strike_yaw_valid_ && input.ins.has_attitude) ? std::abs(wrapPi(strike_yaw_ref_rad_ - yawFromQuat(input.ins.q))) : 0.0;
                if (input.now_s - ram_diag_last_s_ >= 0.4) {
                    ram_diag_last_s_ = input.now_s;
                    const Vec3 dir = horizontalStrikeDir();
                    const double along_board = (input.ins.p.x - strike_ned_.x) * dir.x + (input.ins.p.y - strike_ned_.y) * dir.y;
                    std::printf("[RAM-G] p=(%+.2f,%+.2f,%+.2f) along=%+.3f u_err=%+.0f v_err=%+.0f yaw_err=%+.1f lat=%+.3f alt=%+.3f conf=%.2f rng=%.2f\n",
                                input.ins.p.x, input.ins.p.y, input.ins.p.z, along_board, u_error_px, v_error_px,
                                yaw_err_rad * 57.29577951308232, visual_lateral_trim_m_, visual_altitude_trim_m_,
                                input.target.conf, input.target.range_m);
                }
            }
            if (input.strike_confirmed) {
                // 同一段接触会连续多拍拉高，只在屏蔽窗之外计一次命中。
                const bool duplicate_hit = last_hit_s_ >= 0.0 && input.now_s - last_hit_s_ < config_.rehit_confirm_guard_s;
                if (duplicate_hit) {
                    // 诊断：被去重窗并掉的接触。dt 接近 guard 说明是独立的一段被误并。
                    std::printf("[MISSION] hit-dup dt=%.3f guard=%.2f t=%.2f\n", input.now_s - last_hit_s_, config_.rehit_confirm_guard_s, input.now_s - started_s_);
                    // 关键：这里不能直接 break。一段"长接触"（机体压在板上起不来）会让
                    // strike_confirmed 连续几十秒为真，每拍都落进这个分支 —— 状态机原地
                    // 冻结在 kStrike，output() 继续按法向压板，接触自然永远断不了，形成
                    // 死循环。20261209_192509 实测一段接触连续 53.87 s、累计 134.7 N·s，
                    // 直到外层 290 s 超时被杀。
                    // 计数已由去重窗保证只加一次，这里只补"该不该收尾"的判定，其余一律
                    // 强制转 kRecoil，让机体先离开板面。
                    const bool window_enabled_dup = config_.multi_hit_window_s > 0.0;
                    const double window_left_dup = window_enabled_dup && first_hit_s_ >= 0.0
                                                       ? config_.multi_hit_window_s - (input.now_s - first_hit_s_)
                                                       : -1.0;
                    const bool count_done_dup = config_.multi_hit_count > 0 && hits_confirmed_ >= config_.multi_hit_count;
                    const bool window_done_dup = window_enabled_dup && window_left_dup <= 0.0;
                    if (count_done_dup || window_done_dup) {
                        finishMultiHit(input);
                    } else {
                        enter(MissionState::kRecoil, input.now_s);
                    }
                    break;
                }
                last_hit_s_ = input.now_s;
                ++hits_confirmed_;
                strike_confirmed_ = true;
                strike_miss_count_ = 0;
                // 命中即清零连空计数；只有连续打空才去搜索点复校（一次复校约 5 s）。
                consecutive_miss_ = 0;
                if (first_hit_s_ < 0.0) {
                    // 时间窗从首次合格命中开始算，起飞/巡航/搜索耗时不计入 30 s。
                    first_hit_s_ = input.now_s;
                }
                const bool window_enabled = config_.multi_hit_window_s > 0.0;
                const double window_left_s = window_enabled ? config_.multi_hit_window_s - (input.now_s - first_hit_s_) : -1.0;
                const bool count_done = config_.multi_hit_count > 0 && hits_confirmed_ >= config_.multi_hit_count;
                const bool window_done = window_enabled && window_left_s <= 0.0;
                std::printf("[MISSION] hit %d cap=%d window_left=%.1f t=%.2f\n", hits_confirmed_, config_.multi_hit_count, window_left_s, input.now_s - started_s_);
                if (config_.press_duration_s > 0.0) {
                    // 持续顶压模式：首次合格接触不返航，进入 Press 保持板面接触。
                    enter(MissionState::kPress, input.now_s);
                } else if (!count_done && !window_done) {
                    // 连续撞击：先沿法向外撤，再直接压下一次，不返航。
                    enter(MissionState::kRecoil, input.now_s);
                } else {
                    // 次数或时间窗已满足：撞后不停桨，短时速度指令沿进场反方向后撤，
                    // 随后回起飞点再降落。
                    finishMultiHit(input);
                }
            } else if (input.armor_contact_active && config_.press_duration_s > 0.0) {
                // 初次接触可能因接触点靠近板边而暂时未过 35 mm 中心门限；
                // 只要装甲板确实有接触，就进入 Press 继续把接触点压向板中心，
                // 不能把它当成“没撞到”而在 strike_timeout 后提前返航。
                enter(MissionState::kPress, input.now_s);
            } else if (elapsed_s >= config_.strike_timeout_s) {
                // 连续撞击阶段单轮没撞到，先回后撤点重试，不要直接收工；
                // 连续两次都撞不到才判失败返航，避免偶发丢目标提前结束 30 s 窗口。
                const double window_left_s = config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0
                                                 ? config_.multi_hit_window_s - (input.now_s - first_hit_s_)
                                                 : -1.0;
                const bool retry_allowed = lowVisual()
                    ? (first_hit_s_ < 0.0 ? strike_miss_count_ < 3 : (window_left_s > kMultiHitRetryMarginS && strike_miss_count_ < kMultiHitMaxMiss))
                    : (window_left_s > kMultiHitRetryMarginS && strike_miss_count_ < kMultiHitMaxMiss);
                if (retry_allowed) {
                    ++strike_miss_count_;
                    std::printf("[MISSION] strike miss #%d window_left=%.1f retry\n", strike_miss_count_, window_left_s);
                    // 整轮超时也属于打空：连续两轮打空才回搜索点复校一次（一次约 5 s）。
                    ++consecutive_miss_;
                    rehit_recheck_ = (consecutive_miss_ % 2 == 0) && config_.strike_lateral_gain_m_per_px > 0.0;
                    enter(MissionState::kRecoil, input.now_s);
                } else {
                    returnHome(MissionReason::kStrikeTimeout, input);
                }
            } else {
                if (lowVisual()) {
                    // 水平撞空判据：机体中心已经越过板面中心 0.18 m，说明这一下从板侧
                    // 或板下穿过去了，继续压只会撞基地结构。直接进复检，等检测到再撞。
                    const Vec3 dir = horizontalStrikeDir();
                    const double along_board = (input.ins.p.x - strike_ned_.x) * dir.x + (input.ins.p.y - strike_ned_.y) * dir.y;
                    // 末段视觉测距仍在 0.20 m 外时，EKF 的 along 不可信（低空横向漂
                    // 0.5~0.7 m，实测 EKF 已 +0.18 而真值还在板前 0.4 m）；此时不判过冲，
                    // 让 range 伺服把最后一段飞完。
                    const bool term_range_fresh = visual_term_range_m_ > 0.20 && input.now_s - visual_term_seen_s_ < 0.65;
                    if (along_board > 0.18 && !term_range_fresh) {
                        const double window_left_s = config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0
                                                         ? config_.multi_hit_window_s - (input.now_s - first_hit_s_)
                                                         : -1.0;
                        std::printf("[MISSION] low_visual overshoot along=%+.2f window_left=%.1f -> recoil\n", along_board, window_left_s);
                        if (config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0 && window_left_s < kMultiHitLastCycleMarginS) {
                            finishMultiHit(input);
                        } else {
                            ++consecutive_miss_;
                            enter(MissionState::kRecoil, input.now_s);
                        }
                        break;
                    }
                }
                if (targetUsable(input) && input.target.boot_us > last_target_boot_us_ && input.target_time_s >= last_target_s_) {
                    last_target_boot_us_ = input.target.boot_us;
                    last_target_s_ = input.target_time_s;
                    if (input.target.has_range && std::isfinite(input.target.range_m) && input.target.range_m > 0.0) {
                        last_target_range_m_ = input.target.range_m;
                    }
                }
                if (!strike_aligned_) {
                    // 先在进场点原地把机头对正装甲板中心：只用到 u 像素误差，
                    // 不依赖飞控 yaw 口径，避免绝对航向偏差把机头带歪。
                    if (targetUsable(input)) {
                        const double u_error_px = input.target.u_px - (config_.search_yaw_center_u_px + config_.strike_align_u_offset_px);
                        const double range_for_v = input.target.has_range && std::isfinite(input.target.range_m) && input.target.range_m > 0.1 ? input.target.range_m : last_target_range_m_;
                        const double v_error_px = input.target.v_px - targetVCenterPx(range_for_v, config_.camera_height_above_body_m);
                        // 视觉垂直对中：目标在画面偏上说明机体偏低，需要爬高；
                        // NED z 正向下，所以 v_error 为负时减小高度目标。
                        if (std::abs(v_error_px) > kStrikeAlignVDeadbandPx) {
                            visual_altitude_trim_m_ = std::clamp(visual_altitude_trim_m_ + config_.strike_vertical_gain_m_per_px * v_error_px, -config_.strike_altitude_trim_limit_m, config_.strike_altitude_trim_limit_m);
                        }
                        // 视觉横向偏置只在“复校点 + 机头没再动”的条件下更新（见 kRecoil 分支）：
                        // 对正阶段的 u 误差里混着机头偏航量，拿它直接修横向实测会把接触中心误差
                        // 从 7 mm 拉到 33 mm，所以这里不再从 u 更新横向偏置。
                        if (std::abs(u_error_px) <= kStrikeAlignDeadbandPx && std::abs(v_error_px) <= kStrikeAlignVDeadbandPx) {
                            if (strike_align_since_s_ < 0.0) {
                                strike_align_since_s_ = input.now_s;
                            }
                            if (input.now_s - strike_align_since_s_ >= kStrikeAlignHoldS) {
                                strike_aligned_ = true;
                                // 记下这次“机头已经对准板”时的 u 像素值，复校时用 u - 该值
                                // 衡量横向偏差：偏航安装偏置与对正死区都会被消掉。
                                strike_align_u_ref_px_ = input.target.u_px;
                                has_strike_align_u_ref_ = true;
                                yaw_cmd_since_align_ = false;
                            }
                        } else {
                            strike_align_since_s_ = -1.0;
                        }
                    } else {
                        strike_align_since_s_ = -1.0;
                    }
                    if (!strike_aligned_ && input.now_s - entered_s_ >= kStrikeAlignTimeoutS) {
                        // 目标在进场点丢框时不无限等；几何法向已知，按已知法向压进去。
                        strike_aligned_ = true;
                        // 兜底放行时如果还有检测，就拿当前 u 当参考：复校时量的是“相对此刻
                        // 偏了多少”，机头此后不再动，这个差值仍然等价于横向位置差。
                        if (targetUsable(input)) {
                            strike_align_u_ref_px_ = input.target.u_px;
                            has_strike_align_u_ref_ = true;
                        } else {
                            has_strike_align_u_ref_ = false;
                        }
                        yaw_cmd_since_align_ = false;
                    }
                }
                if (config_.target_mode == TargetMode::kVisual && input.now_s - last_target_s_ >= config_.target_lost_timeout_s) {
                    // 近距末段（测距 <3 m）相机可能因为目标占满/越出视场而丢框，
                    // 此时不退回搜索点，继续沿已知板法向压入。
                    if (!(last_target_range_m_ > 0.0 && last_target_range_m_ < 3.0)) {
                        enter(MissionState::kSearch, input.now_s);
                    }
                }
            }
            break;
        case MissionState::kRecoil: {
            if (input.strike_confirmed) {
                // 诊断：后撤途中又撞上。recoil 分支当前不计数，这里显式留痕，
                // 用来判断“4 段合格接触只记 1 次”里有多少是在后撤过程中被吞掉的。
                std::printf("[MISSION] contact-in-recoil t=%.2f\n", input.now_s - started_s_);
                // 后撤 2 s 还贴在板上，说明第一段 0.40 s 纯上升没有把机体拔出来
                // （接触 token 的 0.3 s 延迟里机体已经被顶进板面）。继续留在这里
                // 只会每拍 break、状态机空转，交给 return_home 的 press_exit
                // （爬 0.55 m + 水平退 1.5 m，12-07 实测 6/6 能出来）收场。
                if (elapsed_s >= 2.0) {
                    finishMultiHit(input);
                    break;
                }
                // 后撤途中又撞上也是物理撞击，必须记一次。只登记计数并跳过本拍的
                // recoil→strike 到位判定（setpoint 仍由 output() 照常生成，后撤不停）。
                const bool duplicate = last_hit_s_ >= 0.0 && input.now_s - last_hit_s_ < config_.rehit_confirm_guard_s;
                if (!duplicate) {
                    last_hit_s_ = input.now_s;
                    ++hits_confirmed_;
                    strike_confirmed_ = true;
                    strike_miss_count_ = 0;
                    consecutive_miss_ = 0;
                    if (first_hit_s_ < 0.0) {
                        first_hit_s_ = input.now_s;
                    }
                    const bool window_enabled = config_.multi_hit_window_s > 0.0;
                    const double window_left_s = window_enabled ? config_.multi_hit_window_s - (input.now_s - first_hit_s_) : -1.0;
                    const bool count_done = config_.multi_hit_count > 0 && hits_confirmed_ >= config_.multi_hit_count;
                    const bool window_done = window_enabled && window_left_s <= 0.0;
                    std::printf("[MISSION] hit %d cap=%d window_left=%.1f t=%.2f recoil=1\n", hits_confirmed_, config_.multi_hit_count, window_left_s, input.now_s - started_s_);
                    if (count_done || window_done) {
                        finishMultiHit(input);
                    }
                }
                break;
            }
            // 卡死保护：命中后若后撤 3 s 仍离不开板面，说明机体已经骑进基地板座凹槽，
            // 推力被接触力抵消——继续 Recoil→复撞只会原地空转（实测同一坐标静止 92 s），
            // 直接结束撞击段返航。
            // 只用水平距离：撞板段的 EKF z 本身就是坏的（190324 接触瞬间 p.z=-0.04，
            // 板心 0.515，差 0.55 m），拿三维距离判"是否还贴着板"会把正常停在
            // 后撤点（水平 0.21 m）也判成卡死，一命中就 finishMultiHit 返航，
            // 多次撞击永远起不来第二下。
            if (lowVisual()) {
                const Vec3 recheck_ned = visualRecheckNed();
                const double window_left_s = config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0
                                                 ? config_.multi_hit_window_s - (input.now_s - first_hit_s_)
                                                 : -1.0;
                if (config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0 && window_left_s < kMultiHitLastCycleMarginS) {
                    finishMultiHit(input);
                    break;
                }
                const Vec3 dp_check = input.ins.p - recheck_ned;
                const bool arrived = norm(dp_check) <= 0.12 && norm(input.ins.v) <= 0.40;
                const bool at_check = arrived || elapsed_s >= config_.visual_recheck_arrive_timeout_s;
                if (at_check && visual_recheck_arrived_s_ < 0.0) {
                    visual_recheck_arrived_s_ = input.now_s;
                    std::printf("[MISSION] low_visual recheck at p=(%.2f,%.2f,%.2f) dp=%.2f v=%.2f t=%.2f\n",
                                input.ins.p.x, input.ins.p.y, input.ins.p.z, norm(dp_check), norm(input.ins.v), elapsed_s);
                }
                if (at_check) {
                    const bool detected = updateEngageConfirm(input);
                    if (detected) {
                        // 复检点的一次性横向修正：机头已用绝对角压在板心方位，
                        // 这里 u 误差只剩“EKF 横向漂了多少”。直接覆盖（不累加），
                        // 下一轮 standoff/push 沿修正后的法向线进场。
                        const double u_error_px = input.target.u_px - (config_.search_yaw_center_u_px + config_.strike_align_u_offset_px);
                        const double yaw_err_rad = input.ins.has_attitude ? std::abs(wrapPi(strike_yaw_ref_rad_ - yawFromQuat(input.ins.q))) : 0.0;
                        if (std::abs(u_error_px) > kStrikeAlignDeadbandPx && yaw_err_rad < 0.12) {
                            visual_lateral_trim_m_ = std::clamp(-config_.strike_lateral_gain_m_per_px * u_error_px,
                                                               -config_.strike_lateral_trim_limit_m,
                                                               config_.strike_lateral_trim_limit_m);
                        } else {
                            visual_lateral_trim_m_ = 0.0;
                        }
                        const double range_v = input.target.has_range && std::isfinite(input.target.range_m) && input.target.range_m > 0.10
                                                   ? input.target.range_m
                                                   : last_target_range_m_;
                        visual_altitude_trim_m_ = std::clamp((input.target.v_px - kTargetImageCenterVPx) * range_v / kVerticalFyPx, -0.30, 0.30);
                    }
                    if (detected && input.now_s - visual_recheck_arrived_s_ >= config_.rehit_settle_s) {
                        // 复检点已经重新看到板：不走 standoff 对正冻结，但保留法向 standoff
                        // （板心下方就是底座，板高横向直撞会翻车），直接进下一轮压入。
                        std::printf("[MISSION] low_visual recheck hit u=%.0f v=%.0f conf=%.2f rng=%.2f lat=%+.3f -> strike (hits=%d)\n",
                                    input.target.u_px, input.target.v_px, input.target.conf, input.target.range_m, visual_lateral_trim_m_, hits_confirmed_);
                        rehit_direct_push_ = false;
                        strike_aligned_ = true;
                        enter(MissionState::kStrike, input.now_s);
                        break;
                    }
                    if (!detected && input.now_s - visual_recheck_arrived_s_ >= config_.visual_recheck_timeout_s) {
                        // 到了复检点仍然看不到板：回搜索点重捕，不允许靠盲撞消耗窗口。
                        std::printf("[MISSION] low_visual recheck timeout seen=0 u=%.0f conf=%.2f -> search\n", input.target.u_px, input.target.conf);
                        enter(MissionState::kSearch, input.now_s);
                        break;
                    }
                }
                break;
            }
            const Vec3 dp_stuck{input.ins.p.x - strike_ned_.x, input.ins.p.y - strike_ned_.y, 0.0};
            if (elapsed_s >= config_.recoil_stuck_timeout_s && norm(dp_stuck) < config_.recoil_stuck_radius_m) {
                std::printf("[MISSION] recoil stuck horiz=%.2f t=%.2f -> return\n",
                            norm(dp_stuck), input.now_s - started_s_);
                finishMultiHit(input);
                break;
            }
            // 撞后沿板法向反向外撤到固定点。目标是相对板心的绝对点，不用“当前位置”
            // 累积，否则撞后 EKF 漂移会把每一轮的起点越带越偏。
            // 后撤只走法向的水平分量：法向 z 分量 0.887，按三维后撤 0.45 m 会同时
            // 抬高 0.40 m，相机被抬到板心上方 0.40 m，而垂直半视场只有 20.8°
            // （0.45 m 处仅 ±0.17 m），板必然出画——实测整段 target=off。
            // 更糟的是压入律沿法向每次只降 0.09 m，追不上每轮抬高的 0.40 m，
            // 高度单调上升后永久停在板顶上方（231053 卡死 30 s 的直接原因）。
            // 后撤只走法向的水平分量，且 rehit_backoff_m 直接表示“水平间距”：
            // 之前按三维法向退 0.45 m，其中 0.40 m 变成竖直抬升，真实水平间距只剩
            // 0.208 m，既没有加速距离（复撞法向速度上不去），相机也被抬到板顶上。
            Vec3 back_target = recoilTargetNed();
            // 打空复校轮改去搜索点：0.35 m 后撤位仍在垂直视场下沿之外，只有搜索点
            // （板前 0.85 m、与板心同高）相机才看得到板。
            if (rehit_recheck_) {
                back_target = search_ned_;
            }
            // 复撞轮若不先把视觉量一遍就压进去，等于开着旧偏置盲撞；到搜索点后
            // 必须等检测真正可用（或硬超时兜底）才起下一轮。
            if (rehit_recheck_ && targetUsable(input)) {
                const double range_for_v = input.target.has_range && std::isfinite(input.target.range_m) && input.target.range_m > 0.1 ? input.target.range_m : last_target_range_m_;
                const double v_error_px = input.target.v_px - targetVCenterPx(range_for_v, config_.camera_height_above_body_m);
                // u 只是“目标相对机头的方位”，机头转过几度它就会整体平移几度：实测复校点
                // u 偏 82–133 px，但机体横向其实只偏了几厘米，偏置全被机头偏航污染，
                // 硬修会把接触中心误差从 7 mm 拉到 33 mm。所以只在对正之后机头没再动过
                // 的情况下才认这个 u 差值（yaw 指令一旦下发就作废，等下一次对正重建参考）。
                const double u_delta_px = input.target.u_px - strike_align_u_ref_px_;
                const bool trim_trusted = has_strike_align_u_ref_ && !yaw_cmd_since_align_;
                if (trim_trusted && std::abs(u_delta_px) > kStrikeAlignDeadbandPx) {
                    const double lateral_target = std::clamp(-config_.strike_lateral_gain_m_per_px * u_delta_px,
                                                             -config_.strike_lateral_trim_limit_m,
                                                             config_.strike_lateral_trim_limit_m);
                    visual_lateral_trim_m_ = 0.7 * visual_lateral_trim_m_ + 0.3 * lateral_target;
                }
                if (std::abs(v_error_px) > kStrikeAlignVDeadbandPx) {
                    visual_altitude_trim_m_ = std::clamp(visual_altitude_trim_m_ + config_.strike_vertical_gain_m_per_px * v_error_px, -config_.strike_altitude_trim_limit_m, config_.strike_altitude_trim_limit_m);
                }
                if (input.now_s - recheck_diag_last_s_ >= 0.5) {
                    recheck_diag_last_s_ = input.now_s;
                    std::printf("[RECHECK] u=%+.0f u_ref=%+.0f u_d=%+.0f v_err=%+.0f trusted=%d lat_trim=%+.3f alt_trim=%+.3f\n",
                                input.target.u_px, strike_align_u_ref_px_, u_delta_px, v_error_px, trim_trusted ? 1 : 0,
                                visual_lateral_trim_m_, visual_altitude_trim_m_);
                }
            }
            // 到位判据必须远小于装甲板半宽（0.0675 m）和中心门限（0.05 m）：
            // 带 0.16 m 横向偏差压进去只会擦到板边，接触不达标就不计命中。
            // 速度门限单列 0.35：撞后回撤是 0.9 m/s 的快速平移，等降到 0.20 才起压
            // 每轮要多花 0.5–0.8 s，而 0.35 m/s 的残余速度沿法向只会多压 3 cm。
            const double back_err = norm(input.ins.p - back_target);
            const bool arrived = back_err <= 0.07 && norm(input.ins.v) <= 0.35;
            // 超时只在横向偏差已经收敛（<=0.12 m，不到板半宽的两倍）时才放行；
            // 否则多等最多 2.5 s。实测从 0.10–0.20 m 横向偏差直接压入会擦边，
            // 擦边后又被弹得更远，一轮空转 8 s。
            const bool timeout_ok = elapsed_s >= config_.rehit_backoff_timeout_s && (back_err <= 0.12 || elapsed_s >= config_.rehit_backoff_timeout_s + 2.5);
            // 撞歪超过 12° 先在后撤位把机头转回来再压：偏航锁定在 Recoil 一直在生效，
            // 这里只是“等它收敛”，不再另起对正状态。硬超时多给 1 s 兜底，避免卡死。
            const double yaw_err_rad = (strike_yaw_valid_ && input.ins.has_attitude) ? std::abs(wrapPi(strike_yaw_ref_rad_ - yawFromQuat(input.ins.q))) : 0.0;
            const bool yaw_ok = yaw_err_rad <= 0.21 || elapsed_s >= config_.rehit_backoff_timeout_s + 3.5;
            // 法向弹跳的到位判据走激光：rng ≥ 0.28 就说明已经退出足够距离，
            // 立刻压回。不能用 EKF 的 back_err —— 撞板段 EKF z 偏 0.30~0.55 m，
            // 几何后撤点在 EKF 里永远"到不了"，只能等硬超时，每击白烧 2.5 s 以上，
            // 30 s 窗口里根本撞不出几次。
            const bool range_back_ok = range_est_valid_ && range_est_m_ >= 0.28 && range_est_m_ < 0.80;
            // 激光放行时不再检查 yaw：压入是 NED 固定方向的纯速度指令，机头朝哪不影响
            // "往板里压"这件事（视觉已经全程 target=off，也不需要机头对正）。
            // 20261209_194345 实测 hit1 之后 target=on 那一拍 yaw=+76.1、yaw_err=+13.9，
            // 被 12° 的 yaw_ok 门限卡住，白等到 timeout+3.5(4.7 s) 才放行。
            const bool ready = elapsed_s >= config_.rehit_settle_s && (range_back_ok || ((arrived || timeout_ok) && yaw_ok));
            // 复校轮额外要求：检测真的可用，或已经等够硬超时兜底（3 帧/0.7 s 会吃光
            // 一轮节奏，这里只在打空后的补校用，正常命中不进这条分支）。
            const bool recheck_wait = rehit_recheck_ && !targetUsable(input) && elapsed_s < config_.rehit_backoff_timeout_s + 2.0;
            const bool recheck_starved = rehit_recheck_ && elapsed_s >= config_.rehit_backoff_timeout_s + 2.0;
            // 时间窗剩余不足一轮（后撤+压入）就不再起新的一轮，直接收尾返航。
            const double window_left_s = config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0
                                             ? config_.multi_hit_window_s - (input.now_s - first_hit_s_)
                                             : -1.0;
            if (config_.multi_hit_window_s > 0.0 && first_hit_s_ >= 0.0 && window_left_s < kMultiHitLastCycleMarginS) {
                finishMultiHit(input);
                break;
            }
            if (ready && !recheck_wait) {
                // 换轮：位置已经回到法向线上就直接压入；被撞弹偏很多时不能硬压——
                // 0.16 m 横向偏差就会擦板边、接触不达标，反而在窗口里空转。
                // 这时退回 standoff 重新对正，宁可多花 1 s也要保证这一下是中心命中。
                strike_align_since_s_ = -1.0;
                strike_stall_since_s_ = -1.0;
                if (rehit_recheck_) {
                    // 视觉复校轮：回到搜索点已经把 u/v 量过一遍，横向偏置已更新，
                    // 这一轮走已知可用的 standoff → 压入路径，机头也重新对正。
                    std::printf("[MISSION] rehit recheck done lat_trim=%+.3f alt_trim=%+.3f starved=%d\n",
                                visual_lateral_trim_m_, visual_altitude_trim_m_, recheck_starved ? 1 : 0);
                    rehit_recheck_ = false;
                    rehit_direct_push_ = false;
                    strike_approach_latched_ = false;
                    strike_aligned_ = false;
                } else {
                    // 窗口模式下一律直接压入：退回 0.8 m standoff 重新对正那条路实测要 5–13 s，
                    // 而且经常钻到板下 0.8 m 触发 recover-alt，在 30 s 窗口里纯属浪费。
                    // 追击式压入目标本身带横向纠偏，0.4 m 的撞后偏移在压入途中就能收敛回去。
                    rehit_direct_push_ = true;
                    strike_approach_latched_ = true;
                    // 机头不再单独“对正”：P0-2 之后 Recoil 每一拍都在下发绝对 yaw，
                    // 后撤途中航向已经收敛到 yaw_ref（实测 p90 3°），这里置 false 只会
                    // 被 enter() 里的 direct_rehit 覆盖，属于死代码，直接删掉。
                }
                enter(MissionState::kStrike, input.now_s);
            }
            break;
        }
        case MissionState::kPress: {
            if (input.strike_confirmed) {
                strike_confirmed_ = true;
            }
            const double press_wall_s = input.now_s - press_start_s_;
            const double tick_dt_s = press_last_tick_s_ >= 0.0 ? std::max(0.0, input.now_s - press_last_tick_s_) : 0.0;
            press_last_tick_s_ = input.now_s;
            if (input.armor_contact_active) {
                press_contact_s_ += tick_dt_s;
                press_contact_run_s_ += tick_dt_s;
                press_last_contact_s_ = input.now_s;
                press_reapply_s_ = 0.0;
                // 连续稳定接触超过 0.5 s 后，之前的恢复次数不再算“连续失败”。
                if (press_contact_run_s_ >= 0.5) {
                    press_recover_count_ = 0;
                }
            } else {
                press_contact_run_s_ = 0.0;
                if (press_reapply_s_ > 0.0) {
                    press_reapply_s_ = std::max(0.0, press_reapply_s_ - tick_dt_s);
                }
            }
            if (press_contact_s_ > 0.0 && press_contact_s_ >= config_.press_duration_s) {
                // 只有累计接触时间达标才算顶压完成；墙钟时间不参与达标判断。
                // press_duration_s=0 时退化为"首次接触即结束"，命中后立刻转入后撤，
                // 不再持续顶压把机身推进基地结构。
                pressReturn(MissionReason::kNone, input);
                break;
            }
            const double wall_limit_s = config_.press_wall_timeout_s > 0.0 ? config_.press_wall_timeout_s : config_.press_duration_s + 10.0;
            if (press_wall_s >= wall_limit_s) {
                // 频繁丢接触/重新压入的超时保护；不能让它替代 contact_time 的达标判断。
                pressReturn(MissionReason::kPressTimeout, input);
                break;
            }
            if (press_recover_) {
                if (input.armor_contact_active) {
                    // 后撤过程中重新接触，直接恢复压入，不浪费一次 episode。
                    press_recover_ = false;
                    press_last_contact_s_ = input.now_s;
                } else if (input.now_s - press_recover_start_s_ >= config_.press_recover_timeout_s) {
                    // 恢复段结束，直接回到 Press 的位置压入目标；不再进入 kStrike，
                    // 避免 kStrike 的 strike_timeout 提前结束整个顶压会话。
                    press_recover_ = false;
                    press_last_contact_s_ = input.now_s;
                    // 给位置环一个完整的重新贴板窗口，窗口内不因暂时无接触再次后撤。
                    press_reapply_s_ = config_.press_reapply_timeout_s;
                }
                break;
            }
            if (!input.armor_contact_active && press_reapply_s_ <= 0.0 && input.now_s - press_last_contact_s_ >= config_.press_contact_loss_timeout_s) {
                const bool recover_limit_hit = config_.press_max_recover_count > 0 && static_cast<int>(press_recover_count_) >= config_.press_max_recover_count;
                const bool episode_limit_hit = config_.press_max_episodes > 0 && static_cast<int>(press_episode_count_) >= config_.press_max_episodes;
                if (recover_limit_hit || episode_limit_hit) {
                    pressReturn(MissionReason::kPressContactLost, input);
                } else {
                    ++press_recover_count_;
                    press_recover_ = true;
                    press_reapply_s_ = 0.0;
                    press_recover_start_s_ = input.now_s;
                    press_recover_ned_ = input.ins.p - Vec3{strike_dir_ned_.x * config_.press_recover_backoff_m, strike_dir_ned_.y * config_.press_recover_backoff_m, 0.0};
                    press_recover_ned_.z = strike_ned_.z - config_.press_altitude_offset_m;
                }
            }
            break;
        }
        case MissionState::kReturnHome:
            if (press_exit_mode_) {
                // 脱离判据是"先到高度、再到位置"，不是时间硬切。
                // 按 press_exit_timeout_s 硬切时实测只抬到 1.426 m（板心 1.081）就被交回
                // 位置指令，水平 12 m 返航误差立刻把姿态压回去，机体又降回板上。
                // 必须先确认已爬到板心上方 press_exit_climb_m，才允许判到位。
                const bool cleared_height = input.ins.p.z <= press_exit_ned_.z;
                if (cleared_height && settled(input, press_exit_ned_)) {
                    press_exit_mode_ = false;
                } else if (elapsed_s >= config_.press_exit_timeout_s) {
                    // 超时兜底：记录实际高度，便于判断是姿态卡死还是爬升太慢。
                    std::printf("[MISSION] press_exit timeout p_z=%.3f gate_z=%.3f cleared=%d t=%.2f\n",
                                input.ins.p.z, press_exit_ned_.z, cleared_height ? 1 : 0, elapsed_s);
                    press_exit_mode_ = false;
                }
            } else if (retreat_mode_) {
                const double retreat_time_s = config_.impact_hold_s + config_.retreat_distance_m / config_.retreat_speed_mps;
                if (elapsed_s >= retreat_time_s) {
                    // 后撤结束不等于返航结束：继续飞回 return_ned_（起飞点），
                    // 由下一拍的 settled(return_ned_) 再切降落。
                    retreat_mode_ = false;
                }
            } else if (settled(input, return_ned_)) {
                enter(MissionState::kLanding, input.now_s);
            } else if (elapsed_s >= config_.return_timeout_s) {
                // 不能一直飞向无法到达的返航点：切飞控自主降落。
                reason_ = MissionReason::kStageTimeout;
                enter(MissionState::kLanding, input.now_s);
            }
            break;
        case MissionState::kLanding:
            if (input.landed && !input.armed) {
                enter(MissionState::kCompleted, input.now_s);
            } else if (elapsed_s >= config_.landing_timeout_s) {
                abort(MissionReason::kStageTimeout, input.now_s);
            }
            break;
        case MissionState::kIdle:
        case MissionState::kCompleted:
        case MissionState::kAborted:
            break;
    }
    return output(input, previous);
}

MissionOutput MissionController::output(const MissionInput& input, MissionState previous) {
    MissionOutput result;
    result.state = state_;
    result.reason = reason_;
    result.state_changed = state_ != previous;
    result.strike_confirmed = strike_confirmed_;
    result.press_elapsed_s = press_start_s_ >= 0.0 ? std::max(0.0, press_contact_s_) : 0.0;
    result.press_wall_s = press_start_s_ >= 0.0 ? std::max(0.0, input.now_s - press_start_s_) : 0.0;
    result.press_episode_count = press_episode_count_;
    result.press_recover_count = press_recover_count_;
    result.press_contact_active = input.armor_contact_active;
    Vec3 visual_vel{};
    const bool visual_ok = visualCenteringVelocity(input, visual_vel);
    switch (state_) {
        case MissionState::kOffboard:
            result.setpoint = positionCommand(home_ned_);
            if (input.offboard_stream_ready && !input.offboard && requestDue(input.now_s)) {
                result.request = FlightRequest::kOffboard;
            }
            break;
        case MissionState::kArming:
            result.setpoint = positionCommand(home_ned_);
            if (!input.armed && requestDue(input.now_s)) {
                result.request = FlightRequest::kArm;
            }
            break;
        case MissionState::kTakeoff:
            result.setpoint = positionCommand(takeoff_ned_);
            break;
        case MissionState::kCruise:
            result.setpoint = positionCommand(cruise_ned_);
            break;
        case MissionState::kReturnHome:
            if (press_exit_mode_) {
                // 脱离分两段：
                // 1) 还没到 gate 高度：沿反法向的水平投影边退边小爬。
                //    只给纯垂直量是不够的 —— 机体正骑在板面上时垂直推力被结构吃掉，
                //    实测 20261207_135838 纯垂直 8 s 只升 0.147 m；
                //    20261207_154934 第二击冲量 4.9 N·s 后更彻底，return_home 40 s
                //    水平位移 0.01 m、高度反而掉了 0.09 m，最后 return_timeout。
                //    水平退开之后板就不再挡垂直通道，爬升才有余量。
                // 2) 到了 gate 高度：交回位置指令做满 press_exit_backoff_m 的水平后撤，
                //    此时机体已离开板面，横向推力不会再把机体压上去。
                if (input.ins.p.z > press_exit_ned_.z) {
                    Vec3 back{-strike_dir_ned_.x, -strike_dir_ned_.y, 0.0};
                    const double back_norm = norm(back);
                    if (back_norm > 1e-6) {
                        back.x /= back_norm;
                        back.y /= back_norm;
                    }
                    result.setpoint = velocityCommand(Vec3{back.x * config_.press_exit_climb_speed_mps,
                                                          back.y * config_.press_exit_climb_speed_mps,
                                                          -config_.press_exit_climb_speed_mps * 0.6});
                } else {
                    result.setpoint = positionCommand(press_exit_ned_);
                }
            } else if (retreat_mode_) {
                if (input.now_s - entered_s_ < config_.impact_hold_s) {
                    // 撞板后先零速保持，给 Gazebo 物理反弹留出可见时间；
                    // 立即给后撤速度会把反弹过程覆盖掉。
                    result.setpoint = velocityCommand(Vec3{});
                } else {
                    result.setpoint = velocityCommand(Vec3{retreat_dir_.x * config_.retreat_speed_mps, retreat_dir_.y * config_.retreat_speed_mps, -kRetreatClimbMps});
                }
            } else {
                result.setpoint = positionCommand(return_ned_);
            }
            break;
        case MissionState::kSearch:
            // 低空视觉分支：一旦末段画面 v 标定过本轮板高，Search 也保持在那个实测高度，
            // 不再回到配置的标称 search_ned_.z（标称与 EKF 实测可差 0.5~0.7 m，
            // 20261209_214155 复检/搜索两次都是在标称高度丢目标）。
            {
                const double search_hold_z = has_visual_plate_z_ ? visual_plate_z_ned_ : search_ned_.z + visual_altitude_trim_m_;
                if (yaw_scan_active_) {
                    // 原地保持搜索点，仅下发小 yaw_rate；不能用“当前位置”作为保持点，
                    // 否则搜索段被风吹偏后会边转边漂进前哨站。
                    Vec3 hold = search_ned_;
                    hold.z = search_hold_z;
                    result.yaw_rate = static_cast<float>(yaw_rate_cmd_rps_);
                    result.yaw_hold_ned = hold;
                } else {
                    Vec3 hold = search_ned_;
                    hold.z = search_hold_z;
                    result.setpoint = positionCommand(hold);
                }
            }
            break;
        case MissionState::kStrike:
            // 翻倒保护：低空撞击段一旦压到板上沿或基座，姿态会瞬间打到 -80° 以上
            // （20261207_142928 ulg：t=40 起 pitch 恒为 -83.4°，thrust z = -1.00 饱和）。
            // 之后位置环再下发什么都是对着一个已经废掉的机体，实测白烧 50 s，
            // 而且 100% 油门顶着板会把 EKF 彻底带飞。
            // 这里持续越界 0.4 s 就中止，让 PX4 走 failsafe，省下整轮时间去查别的。
            if (input.ins.has_attitude) {
                constexpr double kMaxTiltDeg = 60.0;
                const double pitch_deg = std::abs(pitchFromQuat(input.ins.q)) * 57.29577951308232;
                const double roll_deg = std::abs(rollFromQuat(input.ins.q)) * 57.29577951308232;
                if (pitch_deg > kMaxTiltDeg || roll_deg > kMaxTiltDeg) {
                    if (tilt_bad_since_s_ < 0.0) {
                        tilt_bad_since_s_ = input.now_s;
                    }
                    if (input.now_s - tilt_bad_since_s_ >= 0.40) {
                        std::fprintf(stderr, "[STRIKE] tilt abort pitch=%+.1f roll=%+.1f held=%.2f p_z=%.3f rng=%.3f latched=%d hits=%d\n",
                                     pitch_deg, roll_deg, input.now_s - tilt_bad_since_s_,
                                     input.ins.p.z, input.ins.range_down_m,
                                     strike_approach_latched_ ? 1 : 0, hits_confirmed_);
                        abort(MissionReason::kStageTimeout, input.now_s);
                        return output(input, previous);
                    }
                } else {
                    tilt_bad_since_s_ = -1.0;
                }
            }
            if (safeApproach()) {
                Vec3 los_ned{};
                if (!has_approach_hold_ && targetUsable(input) && approach_range_filt_m_ > 0.0 && computeTargetLosNed(input, los_ned)) {
                    const double h_norm = std::hypot(los_ned.x, los_ned.y);
                    const double hx = h_norm > 1e-6 ? los_ned.x / h_norm : 1.0;
                    const double hy = h_norm > 1e-6 ? los_ned.y / h_norm : 0.0;
                    const double psi_des = std::atan2(hy, hx);
                    const double r_horiz = approach_range_filt_m_ * h_norm;
                    const double err_r = r_horiz - config_.approach_standoff_m;
                    double v_fwd = 0.0;
                    if (err_r > 0.08) {
                        v_fwd = std::clamp(0.45 * err_r, 0.0, config_.approach_speed_mps);
                    } else if (err_r < -0.10) {
                        // 过近保护：比安全距离近 10 cm 以上时主动缓慢后退，绝不碰板。
                        v_fwd = std::clamp(0.50 * err_r, -config_.approach_backoff_speed_mps, 0.0);
                    }
                    double vx = hx * v_fwd;
                    double vy = hy * v_fwd;
                    // 水平电子围栏：超出离起飞点最大活动半径时只允许往回飞，禁止继续外飞。
                    const double dx_home = input.ins.p.x - home_ned_.x;
                    const double dy_home = input.ins.p.y - home_ned_.y;
                    const double dist_home = std::hypot(dx_home, dy_home);
                    if (dist_home >= config_.approach_max_travel_m && dist_home > 1e-6) {
                        const double ux = dx_home / dist_home;
                        const double uy = dy_home / dist_home;
                        const double outward = vx * ux + vy * uy;
                        if (outward > 0.0) {
                            vx -= outward * ux;
                            vy -= outward * uy;
                        }
                    }
                    // 垂向安全包线：严格限制在 [approach_min_height_m, approach_max_height_m]（相对起飞点）。
                    const double z_ceil = home_ned_.z - config_.approach_max_height_m;
                    const double z_floor = home_ned_.z - config_.approach_min_height_m;
                    double z_des = config_.approach_track_altitude ? (input.ins.p.z + approach_range_filt_m_ * los_ned.z) : takeoff_ned_.z;
                    z_des = std::clamp(z_des, z_ceil, z_floor);
                    const double vz = std::clamp(0.60 * (z_des - input.ins.p.z), -0.20, 0.20);

                    GuidanceCmd cmd = velocityCommand(Vec3{vx, vy, vz});
                    cmd.has_yaw = true;
                    cmd.yaw = static_cast<float>(psi_des);
                    result.setpoint = cmd;

                    if (approach_diag_last_s_ < 0.0 || input.now_s - approach_diag_last_s_ >= 0.5) {
                        approach_diag_last_s_ = input.now_s;
                        const char* range_src = "none";
                        (void)estimateTargetRangeM(input.target, &range_src);
                        const double r_st = (input.target.has_range && input.target.range_m > 0.0) ? input.target.range_m : -1.0;
                        const double r_bx = (input.target.w_px > 5.0 && cam_fx_ > 0.0) ? (cam_fx_ * config_.visual_plate_width_m / input.target.w_px) : -1.0;
                        std::printf("[APPROACH] r_h=%.2fm(ref=%.2f err=%+.2f src=%s st=%.2f bx=%.2f w=%.1fpx) uv=(%.0f,%.0f) v=(%+.2f,%+.2f,%+.2f) yaw=%+.1fdeg hover=%.1f/%.1fs home_d=%.2f/%.1fm\n",
                                    r_horiz, config_.approach_standoff_m, err_r, range_src, r_st, r_bx, input.target.w_px,
                                    input.target.u_px, input.target.v_px, vx, vy, vz,
                                    psi_des * 57.29577951308232, approach_hover_elapsed_s_, config_.approach_hover_s,
                                    dist_home, config_.approach_max_travel_m);
                    }
                } else {
                    // 目标短暂丢失时原地定点悬停，绝不盲目前冲。
                    const Vec3 hold = has_approach_hold_ ? approach_hold_ned_ : input.ins.p;
                    result.setpoint = positionCommand(hold);
                }
                break;
            }
            // 下视测距的连续估计：有效帧直接用读数，无效帧用 EKF 的相对变化续推。
            // Gazebo 的向下载荷 lidar 在贴板前 0.16 s 会把 scan 彻底停掉
            // （20261207_153905：scans 冻结在 1551、bad 一路涨到 641、range 冻在 5.511），
            // 恰好是本段最需要它的时刻。激光读数本身是可信的绝对量，
            // 而 EKF 低空 z 的偏差方向都不稳定（135838 偏低 0.30、153905 偏高 0.34），
            // 只能拿它 1.5 s 内的变化量做增量，锚点仍用最后一次激光读数。
            if (input.ins.has_range && input.ins.range_down_m > 0.05) {
                range_est_m_ = input.ins.range_down_m;
                range_anchor_range_m_ = range_est_m_;
                range_anchor_z_m_ = input.ins.p.z;
                range_anchor_t_s_ = input.now_s;
                range_est_valid_ = true;
            } else if (range_est_valid_ && input.now_s - range_anchor_t_s_ <= 1.5) {
                // NED z 增大 = 下降 = 离面更近 = range 变小
                range_est_m_ = range_anchor_range_m_ - (input.ins.p.z - range_anchor_z_m_);
                if (range_est_m_ < 0.03) {
                    range_est_m_ = 0.03;
                }
            } else {
                range_est_valid_ = false;
                range_est_m_ = -1.0;
            }
            // 撞板后常见“被弹开 + 掉高”：先纯爬升回板心上方，再交给位置环纠横向。
            // 否则位置环会一边纠横向一边爬升，姿态被占满，实测会在 0.2 m 高度卡住 20 s。
            if (input.ins.p.z > (has_visual_plate_z_ ? visual_plate_z_ned_ : strike_ned_.z) + 0.22) {
                result.setpoint = velocityCommand(Vec3{0.0, 0.0, -kStrikeLostAltitudeClimbMps});
                if (input.now_s - strike_diag_last_s_ >= 1.0) {
                    strike_diag_last_s_ = input.now_s;
                    std::printf("[STRIKE] recover-alt p_z=%.2f floor=%.2f hits=%d cap=%d\n", input.ins.p.z, (has_visual_plate_z_ ? visual_plate_z_ned_ : strike_ned_.z) + 0.22, hits_confirmed_, config_.multi_hit_count);
                }
                break;
            }
            if (input.now_s - strike_diag_last_s_ >= 1.0) {
                strike_diag_last_s_ = input.now_s;
                const double yaw_now_deg = input.ins.has_attitude ? yawFromQuat(input.ins.q) * 57.29577951308232 : 0.0;
                const double yaw_err_deg = input.ins.has_attitude && strike_yaw_valid_ ? wrapPi(strike_yaw_ref_rad_ - yawFromQuat(input.ins.q)) * 57.29577951308232 : 0.0;
                std::printf("[STRIKE] p=(%+.2f,%+.2f,%+.2f) v=(%+.2f,%+.2f,%+.2f) latched=%d aligned=%d hits=%d cap=%d target=%s yaw=%+.1f yaw_ref=%+.1f yaw_err=%+.1f\n",
                            input.ins.p.x, input.ins.p.y, input.ins.p.z, input.ins.v.x, input.ins.v.y, input.ins.v.z,
                            strike_approach_latched_ ? 1 : 0, strike_aligned_ ? 1 : 0, hits_confirmed_, config_.multi_hit_count,
                            input.target.present ? "on" : "off", yaw_now_deg, strike_yaw_ref_rad_ * 57.29577951308232, yaw_err_deg);
            }
            result.reset_guidance = result.state_changed;
            {
                Vec3 term_cmd{};
                if (visualTerminalServo(input, term_cmd)) {
                    // 最后 1.3 m：检测框 range/框宽控前向，u/v 控横向，v_ref 锁高度；
                    // 不再走 standoff 的 EKF 法向线，避免 EKF 横向漂 0.5 m 后停在板前。
                    result.setpoint = velocityCommand(term_cmd);
                    result.yaw_hold_ned = strike_ned_;
                    break;
                }
            }
            if (lowVisual()) {
                // kLowVisual 不再回落到 standoff：standoff 点在板上方 0.40 m
                // （法向 down 0.887 × 0.45），低空 EKF 一旦漂，机体就被拉到板顶以上。
                // 视觉/测距暂时不可用时原地保持触发高度，等 tick 超时进 Recoil 复检。
                result.setpoint = velocityCommand(Vec3{});
                result.yaw_hold_ned = strike_ned_;
                break;
            }
            if (!strike_aligned_) {
                // 对正阶段先退到板面法向线上距板 standoff 的点，机头沿法向指向板中心；
                // 不再从搜索点斜着切进去，否则接触点容易滑到板边。
                Vec3 hold = strike_standoff_ned_;
                hold.z += visual_altitude_trim_m_;
                result.yaw_hold_ned = hold;
                if (targetUsable(input)) {
                    const double u_error_px = input.target.u_px - (config_.search_yaw_center_u_px + config_.strike_align_u_offset_px);
                    if (std::abs(u_error_px) > kStrikeAlignDeadbandPx) {
                        const double rate = std::clamp(kStrikeAlignGainRpsPerPx * u_error_px, -config_.search_yaw_rate_rps, config_.search_yaw_rate_rps);
                        result.yaw_rate = static_cast<float>(rate);
                        // 机头正在被转动：此后复校点测到的 u 不再等价于横向位置，先作废参考。
                        yaw_cmd_since_align_ = true;
                    } else {
                        result.yaw_rate = 0.0F;
                    }
                } else {
                    result.yaw_rate = 0.0F;
                }
                // 复撞轮对正时不要空转：只发 yaw 会让飞机悬停等满对正超时，
                // 实测每击被拖到 5 s（v1.3 是 1.7~3 s）。位置同时保持在板心高度的
                // 后撤点，边转机头边等，对正完成立刻接追击压入。
                if (rehit_direct_push_) {
                    Vec3 hold_pos = recoilTargetNed();
                    hold_pos.z += visual_altitude_trim_m_;
                    result.setpoint = positionVelocityCommand(hold_pos, Vec3{0.0, 0.0, 0.0});
                }
                holding_after_loss_ = false;
            } else {
                if (config_.target_mode == TargetMode::kKnownPose || config_.target_mode == TargetMode::kVisual) {
                    // 视觉模式复用同一套压入律：YOLO 负责搜索确认、机头对准和命中后重捕，
                    // 压入轨迹仍走几何三轴法向（已被 known_pose 验证 8/8 命中）。
                    // 视觉另写的“水平压入”没有板面约束，实测会侧漂 0.5 m 后撞到基地旁结构。
                    // 近板触发：先在板前 standoff 处稳定，再沿已知三维法向给位置+速度压入。
                    // 基地板是 27.5° 斜面，法向以向下为主（NED down ≈ 0.887），
                    // 必须三轴同向压入；只给水平分量会沿板面滑过去、滑橇碰不到板。
                    if (!strike_approach_latched_) {
                        // 第一段：沿法向线退到 standoff 点并悬停。搜索点若被风吹偏或
                        // 从斜上方切入，直接压板会擦到基地塔身/底座，表现为卡住或弹开。
                        Vec3 hold = strike_standoff_ned_;
                        hold.z += visual_altitude_trim_m_;
                        // 低空高度基准切到下视测距 —— 但必须确认测距打在板上。
                        // 板外时激光量到地面（1.2 m 左右），若照单全收，range_err 会把
                        // 目标高度往下拉半米（限幅 0.5），等于把机体直接按进板里：
                        // 20261207_142928 实测 t=40 起 pitch 就锁死在 -83.4°、油门 100%，
                        // 之后 50 s 全是机头戳在板上顶着。
                        // 这里只做"已经比 standoff 更低就不许再降"的单边保护，不做绝对闭环。
                        // kLowVisual 不走这套：低空进场点本来就在板心高度（EKF z 与板心
                        // 只差几厘米），再用下视测距去"夺回高度"会把 standoff 从板上方
                        // 0.40 m 拉到板下（20261209_203058 实测 p.z 从 0.52 掉到 0.17），
                        // 等于从板底穿过去。低空分支直接用几何 standoff 高度。
                        const bool range_on_board = range_est_valid_ && range_est_m_ < 0.80;
                        if (!lowVisual()) {
                            if (range_on_board) {
                                // 已经在板上方：绝不允许目标高度比当前更低，否则会压到板上沿。
                                hold.z = std::min(hold.z, input.ins.p.z);
                            } else if (range_est_valid_ && range_est_m_ > 0.60) {
                                // 远场：机体还在板外（板只覆盖 east 12.49~12.62），激光量到地面，
                                // range ≈ 机体离地高度（20261207_131003 标定 wz 1.226 ↔ range 1.261）。
                                // 用它把 standoff 高度从 EKF 手里夺回来：EKF 低空偏低 0.30 时
                                // 位置环会照着错误的目标多降一段，直接从板上沿切进去（135838）。
                                // 限幅 ±0.25：万一打在塔身/立柱上，不能把飞机拉飞。
                                const double z_corr = std::clamp(range_est_m_ - config_.strike_range_ground_m, -0.25, 0.25);
                                hold.z = input.ins.p.z + z_corr;
                            }
                        }
                        // 横向偏置同样叠到 standoff 点，保证压入线与板宽方向的修正一致。
                        hold.x += visual_lateral_trim_m_ + config_.strike_lateral_bias_m;
                        // 接近限速：距离越近速度越低，否则位置环会冲过 standoff 0.2 m 以上，
                        // 压入时已不在法向线上，会从板上沿擦过去。
                        const Vec3 to_hold{hold.x - input.ins.p.x, hold.y - input.ins.p.y, hold.z - input.ins.p.z};
                        const double dist_hold = norm(to_hold);
                        Vec3 approach_vel{0.0, 0.0, 0.0};
                        if (dist_hold > 1e-3) {
                            const double speed = std::min(0.80, 1.20 * dist_hold);
                            approach_vel.x = to_hold.x / dist_hold * speed;
                            approach_vel.y = to_hold.y / dist_hold * speed;
                            approach_vel.z = to_hold.z / dist_hold * speed;
                        }
                        result.setpoint = positionVelocityCommand(hold, approach_vel);
                        if (lowVisual() && dist_hold > 0.15) {
                            // 低空从板前 0.45 m 进 standoff：位置误差只有 0.4 m，但 PX4
                            // 位置环比速度前馈强，实测会拉到 1.4~2.5 m/s 并冲过法向线。
                            // 这段改用纯速度伺服，末段 0.15 m 再交回位置环。
                            result.setpoint = velocityCommand(approach_vel);
                        }
                        if (lowVisual() && dist_hold <= 0.35 && visual_ok) {
                            // 已在 standoff 附近：直接用检测框 u/v 居中，不再信 EKF 的
                            // 低空高度（实测可偏 0.2~0.3 m），否则会停在板上方/板侧。
                            result.setpoint = velocityCommand(visual_vel);
                        }
                        strike_stall_since_s_ = -1.0;
                        // 到位判据按“板面内 / 法向”分解，不再用 0.18 m 的三维球：
                        // 法向误差只是压入距离长短，无害；板面内误差会原样带到板上，
                        // 直接决定这一下是撞中心还是擦边。0.18 m 的球允许 0.17 m 的
                        // 板面内偏差（板半宽才 0.0675 m），实测 0 击轮就是带着这么大的
                        // 偏差从板上沿/基座旁边滑过去。这里卡板面内 5 cm。
                        const Vec3 dp_hold{input.ins.p.x - hold.x, input.ins.p.y - hold.y, input.ins.p.z - hold.z};
                        const double along_hold = dp_hold.x * strike_dir_ned_.x + dp_hold.y * strike_dir_ned_.y + dp_hold.z * strike_dir_ned_.z;
                        const Vec3 ip_hold{dp_hold.x - strike_dir_ned_.x * along_hold,
                                           dp_hold.y - strike_dir_ned_.y * along_hold,
                                           dp_hold.z - strike_dir_ned_.z * along_hold};
                        const double ip_err = norm(ip_hold);
                        // along_hold = (p - standoff)·法向：正 = 还在法向线上、离板更远；
                        // 负 = 已经越过 standoff 往板里压了。原来用 abs()，越过去也算"没到位"，
                        // 于是 190324/190631 两轮都在板上方干等满 6.0 s 超时才放行
                        // （日志 along=-0.140 / -0.226，p 其实已经压到板心 n/e）。
                        // 越过就该立刻 latch，只有"还差 12 cm 以上没到"才继续等。
                        // 速度门限放宽到 0.50：等待 standoff 时垂直环一直在压（实测 |v|=0.42），
                        // 用 settled_speed 0.20 判"停稳"永远不成立，只能等满 6.0 s 硬超时
                        // （190324/190631/191638 三轮都在板上方空等 6 s，白烧窗口时间的 20%）。
                        // 速度门限放宽到 0.90：0.50 仍被实测 |v|=0.56 卡住（192509 的
                        // along=-0.180、ip_err=0.023 全满足，只差速度，仍等满 6.0 s）。
                        // along<=0.12 已经保证不会在半路上提前 latch，进门速度高一点也无害。
                        const bool at_standoff = ip_err <= 0.05 && along_hold <= 0.12 && norm(input.ins.v) <= 0.90;
                        const double standoff_elapsed = input.now_s - entered_s_;
                        const bool standoff_timeout = standoff_elapsed >= 6.0 && (ip_err <= 0.08 || standoff_elapsed >= 8.5);
                        if (at_standoff || standoff_timeout) {
                            strike_approach_latched_ = true;
                            // 记录 standoff 处的实测离板距离，作为压入段测距闭环的原点。
                            // 用相对量而不是绝对目标：激光安装高度、机体姿态都会改变读数，
                            // 只有"从 standoff 往板面方向压多少"是确定的。
                            // 板外（量到地面）时不取，压入段退回 EKF 高度。
                            strike_range_ref_ = range_on_board ? input.ins.range_down_m : -1.0;
                            std::printf("[STRIKE] standoff latch ip_err=%.3f along=%.3f p_z=%.3f rng=%.3f on_board=%d t=%.1f\n",
                                        ip_err, along_hold, input.ins.p.z, input.ins.range_down_m,
                                        range_on_board ? 1 : 0, standoff_elapsed);
                            if (!at_standoff) {
                                // 没对正就放行时必须留证据：擦边失败的复盘全靠这一行。
                                std::fprintf(stderr, "[STRIKE] standoff timeout ip_err=%.3f along=%.3f t=%.1f\n", ip_err, along_hold, standoff_elapsed);
                            }
                        }
                    } else {
                        Vec3 push = strike_push_ned_;
                        // 目标只压进板面 0.02 m：以前用 0.20 m 时目标点落在板心下方 0.18 m，
                        // 视觉进场从上方斜切进来会先沿板面滑到底座，再压到板下。
                        push.x += strike_dir_ned_.x * 0.02;
                        push.y += strike_dir_ned_.y * 0.02;
                        push.z += strike_dir_ned_.z * 0.02;
                        // 视觉横向偏置：只动板面内的横向分量（≈NED 北向），法向分量保持不动，
                        // 这样修的是“撞偏了往哪边挪”，不会削弱压入冲量。
                        push.x += visual_lateral_trim_m_ + config_.strike_lateral_bias_m;
                        // 压入律沿用 known_pose 验证过的追击式目标：目标 = 当前位置 + 横向误差 + 法向
                        // 前视。但前视只能给 0.06 m：板是 27.5° 斜面，法向的 down 分量 0.887，
                        // 0.10 m 前视等于把瞄准点放到板心下方 0.089 m，而板半高只有 0.0625 m——
                        // 每一下都瞄在板下沿外，贴板 2 cm 也碰不到（235218 实测 hits=0、
                        // 卡在 off 板下沿 92 s）。改成 0.06 m 后垂直偏差 0.053 m，落在板面内。
                        constexpr double kStrikeForwardLookM = 0.06;
                        const double dist_to_push = norm(push - input.ins.p);
                        Vec3 err{push.x - input.ins.p.x, push.y - input.ins.p.y, push.z - input.ins.p.z};
                        const double along = err.x * strike_dir_ned_.x + err.y * strike_dir_ned_.y + err.z * strike_dir_ned_.z;
                        Vec3 aim = input.ins.p;
                        aim.x += (err.x - strike_dir_ned_.x * along) + strike_dir_ned_.x * kStrikeForwardLookM;
                        aim.y += (err.y - strike_dir_ned_.y * along) + strike_dir_ned_.y * kStrikeForwardLookM;
                        aim.z += (err.z - strike_dir_ned_.z * along) + strike_dir_ned_.z * kStrikeForwardLookM;
                        // 高度硬下限：不许压到板心以下 0.03 m（原 0.08 已超过板半高 0.0625，
                        // 位置环会把机体稳在板下沿外侧，看得见板却永远撞不上）。
                        // 硬上限同样必要：撞斜板会被弹高 0.3~0.5 m，追击律每拍只降 0.05 m，
                        // 追不回来就会永久停在板顶上方（相机跟着高、板出画 → 整段 target=off）。
                        // NED 的 z 越大越低，所以“不许更高”是给下限值。
                        // 另外整体上抬 30 mm：机体滑橇/机臂在重心前下方，按重心压到板心时
                        // 实际接触点落在板面下方约 30 mm（235547/235822 实测 v 中位 -29.3 mm，
                        // 22 段里 15 段 |v|>|u|），上抬后接触点才回到板心。
                        // 压入段的垂直闭环：以"激光到正下方反射面的距离"为唯一高度基准。
                        //
                        // 为什么不能用 EKF 的 z：实测低空（离板 0.3~0.6 m）EKF 高度比真值
                        // 低约 0.30 m（20261207_135838：激光与真值一致报机上 0.34~0.37 m，
                        // EKF 同期报 world 1.07~1.12 而真值 1.366~1.386）。位置环据此多降
                        // 0.30 m，正好从板上沿（1.141 m）切进去，把机头插进板与基座之间。
                        //
                        // 为什么不能再用"latch 时刻的相对参考"：latch 判据用的是 EKF 的
                        // 板面内误差，而 EKF 自己就骗了 0.3 m。20261207_143542 实测
                        // t=5.6 就 latch，当时 rng=1.130（还在 1.1 m 外量到地面）、
                        // on_board=0，ref 被置 -1，整段压入退回 EKF，于是又压穿。
                        // 改成绝对目标后，只要测距确认打在近板结构上就直接闭环。
                        //
                        // 标定点：20261207_131003（中心误差 11.7 mm，历史最好）机体贴住板面
                        // 那一刻 range 稳定在 0.09~0.12，所以绝对目标取 strike_range_contact_m
                        // （0.11），比它小就是要往上抬，比它大就继续下降。
                        constexpr double kRangeOnBoardM = 0.80;
                        // 低空分支不用下视测距做高度基准：板是 27.5° 斜面，机体从板上方
                        // 沿法向下降时，激光会先打到板顶边缘（20261209_203833 实测
                        // p.z=0.41、rng=0.04，其实离板心还有 10 cm），range<0.11 直接把
                        // 高度环往上拉，飞机停在板上方怎么也压不到。低空改用 EKF z
                        // 闭环到板心上方 25 mm，并在最后 8 cm 把下降速度收到 0.12 m/s。
                        const bool low_ekf_height = lowVisual();
                        // 闭环到板心下方 15 mm：留 0.06 m/s 的下降速度，接触法向冲量
                        // 才够 0.015 N·s；完全停在板心高度只剩水平分量 0.013 N·s，会判不合格。
                        const double z_ref = low_ekf_height ? (strike_ned_.z + 0.015 + visual_altitude_trim_m_) : (strike_ned_.z - kStrikeHeightBiasM);
                        const bool range_push_loop = !low_ekf_height && range_est_valid_ && range_est_m_ < kRangeOnBoardM;
                        const double range_target = config_.strike_range_contact_m;
                        const double z_floor = z_ref + 0.03;
                        // 上界的本意是"被弹高时别追不回来"，不是"锁死在板心上方 1 cm"。
                        // 20261209_174404 实测反例：机体沿法向压入时被 EKF 的低空偏差带着
                        // 掉到法向线下方 0.17 m，追击律本想把 aim.z 抬到 0.844（世界 0.75 m、
                        // 板心下方 0.17 m 的对称位置），却被 z_ceil=0.609 硬夹到 0.649，
                        // 等于命令"继续往下"，最后从板下方穿过去，rng 全程 ≥1.13、
                        // 一次接触都没有。放宽到板心上方 0.25 m：追击律能把掉下去的机体
                        // 抬回板面；真正防止"弹高后追不回来"的是下面 stage_vel.z 的
                        // -2*z_err（0.25 m 偏差给 0.5 m/s，被 ±0.40 限到 0.40），足够。
                        const double z_ceil = z_ref - 0.25;
                        if (!range_push_loop) {
                            // 测距不可用（还在远场量地面 / 被大姿态打飞 / 回波丢失）时，
                            // 仍用 EKF 的板心闭环，但把限幅收紧，绝不允许压到板下沿以外。
                            if (aim.z > z_floor) {
                                aim.z = z_floor;
                            }
                            if (aim.z < z_ceil) {
                                aim.z = z_ceil;
                            }
                        } else {
                            // 测距可用时垂直方向完全交给下面的速度环：把位置目标的 z 设成
                            // 当前 z，等于对位置环声明"垂直方向没有误差"，它只纠水平，
                            // 不会再拿被下洗带偏 0.30 m 的 EKF z 去多降一段。
                            aim.z = input.ins.p.z;
                        }
                        // 贴住后加压：dist 越小，法向前馈越大。已经被板挡住时这部分速度
                        // 不会真的跑出去，只会转成接触力；万一没挡住，下面的 along < -0.03
                        // 越界保护会立刻收住。
                        // 120425 实测：dist 在 0.09~0.19 之间震荡 100 s，stage_vel 恒为
                        // 0.35 east，3 个 episode 的冲量 0.000/0.060/0.110 N·s 全部不合格。
                        double press_speed = config_.strike_speed_mps;
                        if (dist_to_push < 0.25) {
                            const double t = 1.0 - std::clamp(dist_to_push / 0.25, 0.0, 1.0);
                            press_speed = config_.strike_speed_mps * (1.0 + config_.strike_press_boost * t);
                        }
                        Vec3 stage_vel{strike_dir_ned_.x * press_speed,
                                       strike_dir_ned_.y * press_speed,
                                       strike_dir_ned_.z * press_speed};
                        // 纯速度段的 z 不能直接用法向的 0.887 前馈：贴近板时 dist 只剩 0.2 m，
                        // 0.665 m/s 向下会在 0.2 s 内把机体压过板下沿，随后被结构挡住再也出不来
                        // （235218 实测贴板 2 cm、卡在板下沿外 92 s、hits=0）。
                        // 高度改成板心闭环、限 ±0.30，水平 0.35 m/s 的进入速度保留，接触冲量仍够。
                        const double z_err_vs_center = range_push_loop
                            // 测距口径：实测大于目标 = 还在板面上方，需要继续下降。
                            // NED 下 stage_vel.z 为正才是下降，所以取 目标-实测。
                            ? (range_target - range_est_m_)
                            : (input.ins.p.z - z_ref);
                        // 低于板心时（NED z 更大 = 更低）要更强的上拉：122910 实测 p.z 漂到
                        // 0.64，而板底只有 0.6314——飞机整段贴在板下沿外，34 条 [PUSH] 里
                        // dist 一次都没进到 0.09，顶着空转 12 s 直到 strike_timeout。
                        // 1.2 增益在 7 cm 偏差下只给 0.085 m/s，拉不回来。
                        // 20261209_194345：合格只需要 Jn=0.036 N·s，但压入段 vz 给到 +0.28、
                        // 法向总速 0.54，接触瞬间 pitch 69° / roll 134° 直接翻掉。压入不需要
                        // 那么猛，下降限幅从 0.40 收到 0.25，让激光在板面处自然止住。
                        const double vz_limit = (z_err_vs_center > 0.0) ? 0.25 : 0.30;
                        // z 只用纯高度闭环：法向 z 前馈（0.67~0.90 m/s）会和 -2*z_err 的
                        // 高度环打架，实测在垂直方向激起 -0.13~0.64 的振荡（190830），
                        // 撞完一次被弹到板下 40 cm 再慢慢爬回，30 s 窗口里被吃掉 21 s。
                        // 撞板冲量改由横向分量提供：把 strike_speed_mps 从 0.75 提到 1.10。
                        stage_vel.z = std::clamp(-2.0 * z_err_vs_center, -vz_limit, vz_limit);
                        if (lowVisual()) {
                            if (range_est_valid_ && range_est_m_ < 0.80) {
                                // 下视测距已经打在板面/近板结构上：用它做高度 hold。
                                // 0.11 是历史接触标定（贴住瞬间 range 0.09~0.12）；
                                // 比 0.11 大就下降，小就停/微抬，绝不再像旧逻辑那样
                                // range<0.11 直接上拉（203353 就是这样停在板上方 10 cm）。
                                const double range_err = range_est_m_ - 0.11;
                                if (range_err > 0.03) {
                                    stage_vel.z = std::clamp(3.0 * range_err, 0.0, 0.25);
                                } else {
                                    // 已经贴到/低于 0.11：保持高度，绝不上拉。
                                    // 20261209_205819 实测 range 0.07 时旧逻辑 -0.08 上拉，
                                    // 机体在板顶上方 12 cm 被抬走，随后 along 过冲 0.18 m 判 miss。
                                    stage_vel.z = 0.0;
                                }
                            } else {
                                // 测距还没打在板上：只能用 EKF 高度环，但把限幅收紧。
                                const double dz = input.ins.p.z - z_ref;
                                const double down_cap = std::abs(dz) < 0.08 ? 0.12 : 0.25;
                                stage_vel.z = std::clamp(-2.0 * dz, -0.20, down_cap);
                                if (dz > 0.05) {
                                    stage_vel.z = -0.15;
                                }
                            }
                        }
                        if (visual_ok) {
                            // 视觉在环：横向用 u 居中，垂向用 v 居中。EKF 低空高度实测
                            // 可偏 0.2~0.3 m（20261209_204341 真值已到板高、EKF 还报低
                            // 0.2 m，压入段一路“下降”其实在板顶上方飞过），不能再让
                            // EKF 单独决定高度。目标在画面里消失后自动退回上面的 EKF 环。
                            stage_vel.x += visual_vel.x;
                            stage_vel.y += visual_vel.y;
                            // 已经贴到近板结构（range<0.25）时，激光比相机 v 更可信，
                            // 不再用视觉 v 覆盖高度。
                            if (!(range_est_valid_ && range_est_m_ < 0.25)) {
                                stage_vel.z = visual_vel.z;
                            }
                        }
                        // 末段只给速度：aim 只带 0.06 m 前视，位置环为了对正横向会把下行压回去，
                        // 20261209_195327 实测改成"全程 positionVelocityCommand"后 episodes=0。
                        if (dist_to_push <= 0.35) {
                            result.setpoint = velocityCommand(stage_vel);
                        } else {
                            result.setpoint = positionVelocityCommand(aim, stage_vel);
                        }
                        if (input.now_s - push_diag_last_s_ >= 0.4) {
                            push_diag_last_s_ = input.now_s;
                            const GuidanceCmd& cmd = *result.setpoint;
                            std::printf("[PUSH] p=(%+.2f,%+.2f,%+.2f) aim=(%+.2f,%+.2f,%+.2f) dist=%.2f mode=%d v_cmd=(%+.2f,%+.2f,%+.2f) p_cmd=(%+.2f,%+.2f,%+.2f) rng=%.2f%s est=%.2f ev=%d rl=%d\n",
                                        input.ins.p.x, input.ins.p.y, input.ins.p.z,
                                        aim.x, aim.y, aim.z, dist_to_push, static_cast<int>(cmd.mode),
                                        cmd.vx, cmd.vy, cmd.vz, cmd.x, cmd.y, cmd.z,
                                        input.ins.range_down_m, input.ins.has_range ? "" : "(no)",
                                        range_est_m_, range_est_valid_ ? 1 : 0, range_push_loop ? 1 : 0);
                        }
                        // 俯冲保护：越过板面 3 cm 还没有接触，说明这一下擦边没撞上，
                        // 必须立刻收住。否则 0.35 m 的纯速度段会一路下压（0.67 m/s），
                        // 实测直接扎到板下 1 m 撞地，recover-alt 拉不回来。
                        // 越界保护只在"真的压到板面以下"时才收口。原来的 along < -0.03
                        // 把水平过冲也算进去了：p 比 push 点 east 多走 0.16 m 时
                        // along = -0.043，飞机明明还没碰到板就被判 miss、退回 standoff。
                        // 20261207_155734 实测 12 s 内重置 4 次（t=7.8/9.5/9.6/9.7），
                        // 每次都在板前 0.2 m、比板心高 0.07 m 的位置打转，一次都没接触。
                        const bool overshoot_depth = range_push_loop ? (range_est_m_ < 0.05)
                                                                    : (input.ins.p.z > z_ref + 0.02);
                        if (dist_to_push <= 0.35 && along < -0.03 && overshoot_depth) {
                            if (config_.multi_hit_window_s > 0.0) {
                                // 擦边没撞上：连空两轮才回搜索点复校，单次擦边仍走快循环。
                                ++consecutive_miss_;
                                rehit_recheck_ = (consecutive_miss_ % 2 == 0) && config_.strike_lateral_gain_m_per_px > 0.0;
                                enter(MissionState::kRecoil, input.now_s);
                            } else {
                                strike_approach_latched_ = false;
                            }
                            break;
                        }

                        const double v_along = input.ins.v.x * strike_dir_ned_.x + input.ins.v.y * strike_dir_ned_.y + input.ins.v.z * strike_dir_ned_.z;
                        // 卡住判据原来要求 dist>0.30，但贴板推不动时 dist 只有 0.15~0.20 m，
                        // 永远不进这个分支——表现为机体顶着结构、速度≈0、状态一直停在 strike
                        // 直到窗口耗尽（235218 卡了 92 s）。降到 0.05 m 覆盖贴板卡死，超时也减半。
                        // 卡住判据用“沿法向的推进速度”而不是总速度：贴着板蹭的时候
                        // 横向抖动会把 norm(v) 抬到 0.05~0.15，旧的 norm(v)<0.06 永远
                        // 不成立，表现为顶在板上一直不动也不退（120425 卡了 100 s，
                        // hits 停在 1，直到 RUN_TIMEOUT 掐断）。
                        // 卡住判据的阈值从 0.06 抬到 0.10：贴着板横向抖动会把 v_along 顶上
                        // 0.06~0.09，旧阈值不触发，机体就一直顶在板上轻蹭（183437 的 #3/#4/#5
                        // 冲量 0.056~0.064 N·s，卡了 8.8 s）。超时同时从 0.8 s 收到 0.40 s。
                        const bool stalled = dist_to_push > 0.05 && v_along < 0.10;
                        if (v_along < -0.20) {
                            // 撞板反弹：机体被弹离板面。
                            if (config_.multi_hit_window_s > 0.0) {
                                // 连续撞击模式：反弹说明这一下没达标（多半偏了），
                                // 直接回后撤点重新从法向线上压，比退回 0.8 m standoff 省一半时间。
                                enter(MissionState::kRecoil, input.now_s);
                                break;
                            }
                            // 单次撞击模式：退回 standoff 重新对正，避免原地顶着空气耗到超时。
                            strike_approach_latched_ = false;
                            strike_stall_since_s_ = -1.0;
                        } else if (stalled) {
                            if (strike_stall_since_s_ < 0.0) {
                                strike_stall_since_s_ = input.now_s;
                            } else if (input.now_s - strike_stall_since_s_ >= 0.40) {
                                // 顶在基地外壳/底座上推不动：退回 standoff 重新对正再压。
                                strike_stall_since_s_ = -1.0;
                                if (config_.multi_hit_window_s > 0.0) {
                                    // 窗口内走后撤点（板心高度，0.45 m）比退 0.8 m standoff 快一倍。
                                    ++consecutive_miss_;
                                    rehit_recheck_ = (consecutive_miss_ % 2 == 0) && config_.strike_lateral_gain_m_per_px > 0.0;
                                    enter(MissionState::kRecoil, input.now_s);
                                    break;
                                }
                                strike_approach_latched_ = false;
                            }
                        } else {
                            strike_stall_since_s_ = -1.0;
                        }
                    }
                    holding_after_loss_ = false;
                } else {
                    // 视觉压入：机头已由 u 像素误差对准板心，这里水平朝板心飞，
                    // 高度只由视觉 v 误差（visual_altitude_trim_m_）和高度保持修正。
                    // 不能再沿几何法向压入（down 0.887）：视觉进场点在板前同高，
                    // 沿法向会先扎到板下 0.5 m 的底座。水平撞 27.5° 斜板仍有
                    // 0.46 的法向分量，足以触发接触。
                    const Vec3 to_board{strike_ned_.x - input.ins.p.x, strike_ned_.y - input.ins.p.y, 0.0};
                    const double horizontal = norm(to_board);
                    Vec3 vel{0.0, 0.0, 0.0};
                    if (horizontal > 1e-3) {
                        // 接近限速：贴到 0.3 m 内还按 0.75 m/s 冲，接触一旦没挡住就会直接
                        // 穿过 27.5° 斜板落到板后 1 m，剩下整段窗口都在慢慢爬回来
                        // （085546 就是这样：hits=6 之后 p 停在 east=12.5，板在 11.45）。
                        // 与几何分支的 speed = min(0.80, 1.20*dist) 保持同一口径。
                        const double speed = std::min(config_.strike_speed_mps, 1.20 * horizontal);
                        vel.x = to_board.x / horizontal * speed;
                        vel.y = to_board.y / horizontal * speed;
                    }
                    // 纵向只给 0.25 m 前视，避免位置环加速超调；高度目标跟随当前值 + 视觉 trim。
                    Vec3 push = input.ins.p;
                    const double step = std::min(horizontal, 0.25);
                    if (horizontal > 1e-3) {
                        push.x += to_board.x / horizontal * step;
                        push.y += to_board.y / horizontal * step;
                    }
                    push.z += visual_altitude_trim_m_;
                    // 前飞时会产生低头/下沉，用 INS 高度误差给垂直速度前馈。
                    const double vz_hold = std::clamp(-kStrikeAltitudeHoldGain * (input.ins.p.z - push.z), -kStrikeVerticalSpeedLimit, kStrikeVerticalSpeedLimit);
                    vel.z = vz_hold;
                    result.setpoint = positionVelocityCommand(push, vel);
                    holding_after_loss_ = false;
                }
            }
            break;
        case MissionState::kRecoil: {
            if (lowVisual()) {
                // 撞后先纯上升 detach_hold_s，把机体从斜面上拔出来；再水平后撤到
                // 板前 visual_recheck_backoff_m（板心高度）的复检点。复检点不抬升，
                // 相机保持水平前视，板一直在画面里。
                if (input.now_s - started_s_ < config_.visual_detach_hold_s) {
                    result.setpoint = velocityCommand(Vec3{0.0, 0.0, -config_.visual_detach_climb_mps});
                } else {
                    const Vec3 back = visualRecheckNed();
                    const Vec3 to_back = back - input.ins.p;
                    const double back_dist = norm(to_back);
                    Vec3 back_vel{0.0, 0.0, 0.0};
                    if (back_dist > 1e-3) {
                        const double speed = std::min(config_.rehit_backoff_speed_mps, 1.4 * back_dist);
                        back_vel = to_back / back_dist * speed;
                    }
                    result.setpoint = positionVelocityCommand(back, back_vel);
                }
                holding_after_loss_ = false;
                break;
            }
            // ---- 法向弹跳：多次撞击的核心循环 ----
            // 板是 27.5° 斜面，外法向 (east -0.462, up +0.887)，89% 是竖直的。压入
            // 沿这个法向完成，所以退出也必须沿反法向（向上 89%、向西 46%），而不是
            // 水平拖 0.21 m —— 后者等于把机臂沿板面蹭，实测两轮 roll 121°/129° 翻掉
            // （192100 真值 down +0.66 → +1.40，落到基地上）。
            //
            // 退出距离同样不能用 EKF 的 z：撞板段 EKF 偏 0.30~0.55 m
            // （190324 接触瞬间 p.z=-0.04，板心 0.515），拿它算"退到 0.22 m 外"永远退不准。
            // 下视激光才是现成标尺：贴板 rng 0.09~0.12、离板 0.30 时 rng≈0.30、
            // 离开板面就跳到 1.1（量到地面）。所以这里直接闭合在 rng 上：
            //   rng < 0.30 → 沿反法向退；rng ≥ 0.30 → 停住（状态机立刻压回去）。
            // 一个周期 = 检测 0.3 s + 退 0.2 m + 压 0.2 m ≈ 1.2 s，
            // 横向位移只有 ±0.09 m，始终在板正上方，因此不需要重新对正。
            constexpr double kRehitOutRangeM = 0.30;
            const bool range_on_plate = range_est_valid_ && range_est_m_ > 0.02 && range_est_m_ < 0.80;
            if (range_on_plate && !rehit_recheck_) {
                const double need_out = kRehitOutRangeM - range_est_m_;
                Vec3 v{0.0, 0.0, 0.0};
                if (need_out > 0.01) {
                    const double speed = std::min(0.45, 1.5 * need_out + 0.10);
                    v.x = -strike_dir_ned_.x * speed;
                    v.y = -strike_dir_ned_.y * speed;
                    v.z = -strike_dir_ned_.z * speed;
                }
                // 横向同时保持回板心线（z 传当前值 = 对位置环声明竖直方向无误差，
                // 竖直只走上面这条激光速度），否则接触冲量把机体沿 +东 推出去就回不来：
                // 20261209_194909 一路漂到 p.y=7.79（板心 11.45），整轮只打中一次。
                const Vec3 hold{strike_ned_.x, strike_ned_.y, input.ins.p.z};
                result.setpoint = positionVelocityCommand(hold, v);
                holding_after_loss_ = false;
                break;
            }
            // 激光不在板上（还没贴过板，或已经被撞离到 1.1 m 量级）：退回几何后撤点。
            Vec3 back_target = recoilTargetNed();
            // 复校轮与状态机一致：目标是搜索点，否则飞机在搜索点却被位置环拉回板下。
            if (rehit_recheck_) {
                back_target = search_ned_;
            }
            // 与状态机投的 back_target 必须逐字一致，否则到位判据永远不满足。
            back_target.z += visual_altitude_trim_m_;
            // 后撤用“位置 + 限速速度”而不是纯位置：撞后高度/侧向常被弹开 0.3 m 以上，
            // 纯位置指令会在目标附近反复过冲（实测 z 在 0.05/-0.04/0.56 之间摆），
            // 限速接近能把收敛时间压到 0.5 s 内，也让 rehit 到位判据能真正满足。
            const Vec3 to_back{back_target.x - input.ins.p.x, back_target.y - input.ins.p.y, back_target.z - input.ins.p.z};
            const double back_dist = norm(to_back);
            Vec3 back_vel{0.0, 0.0, 0.0};
            if (back_dist > 1e-3) {
                const double speed = std::min(config_.rehit_backoff_speed_mps, 1.4 * back_dist);
                back_vel.x = to_back.x / back_dist * speed;
                back_vel.y = to_back.y / back_dist * speed;
                back_vel.z = to_back.z / back_dist * speed;
            }
            // 试过“仍接触时先沿外法向+上拉一把”的逃逸：单轮 7 击、随后两轮 2/0 击，
            // 三轮回退到 P0-2 均值以下（4.4）。原因是 watcher 的 contact_active 在
            // episode 收尾后还会保持 0.3~0.5 s，逃逸被反复触发，把本来要压上去的
            // 机体又拉开；0 击那轮 120 s 只有 0.08 s 接触。此处回退，接触分离仍交给
            // 位置目标 + 限速后撤。
            result.setpoint = positionVelocityCommand(back_target, back_vel);
            holding_after_loss_ = false;
            break;
        }
        case MissionState::kPress:
            if (press_recover_) {
                // 接触丢失后的短后撤：位置环退回板外 0.4 m，给重新接触留出空间。
                result.setpoint = positionCommand(press_recover_ned_);
            } else {
                // 顶压不是“撞一下”：把位置目标持续压进板面 press_depth_m，
                // 只用很小的法向前馈维持贴板，力主要由位置环的压入量产生。
                Vec3 push = strike_ned_;
                push.x += strike_dir_ned_.x * config_.press_depth_m;
                push.y += strike_dir_ned_.y * config_.press_depth_m;
                push.z -= config_.press_altitude_offset_m;
                const double vz_hold = std::clamp(-kStrikeAltitudeHoldGain * (input.ins.p.z - push.z), -kStrikeVerticalSpeedLimit, kStrikeVerticalSpeedLimit);
                result.setpoint = positionVelocityCommand(push, Vec3{strike_dir_ned_.x * config_.press_forward_speed_mps, strike_dir_ned_.y * config_.press_forward_speed_mps, vz_hold});
            }
            holding_after_loss_ = false;
            break;
        case MissionState::kLanding: {
            // 先在起飞点正上方保持 XY 垂直下降，贴近平台后再把控制权交给飞控。
            // 直接 kLand 会让 PX4 在当前位置自由下降，窄起飞台上容易被风吹偏/弹飞。
            Vec3 landing_ned = home_ned_;
            landing_ned.z = home_ned_.z + 0.08;
            const double over_home = std::hypot(input.ins.p.x - home_ned_.x, input.ins.p.y - home_ned_.y);
            const double altitude_above_home = home_ned_.z - input.ins.p.z;
            const bool ready_to_land = over_home <= 0.18 && altitude_above_home <= 0.30;
            if (ready_to_land) {
                if (input.armed && requestDue(input.now_s)) {
                    result.request = FlightRequest::kLand;
                }
            } else {
                result.setpoint = positionCommand(landing_ned);
            }
            break;
        }
        case MissionState::kIdle:
        case MissionState::kPreflight:
        case MissionState::kCompleted:
        case MissionState::kAborted:
            break;
    }
    // 撞击/后撤段把锁定偏航和位置或速度指令同帧下发。
    // 只在没有 yaw_rate 控制的拍次挂 yaw：对正段用的是 yaw_rate（视觉 u 误差），
    // 两个航向环同时生效会互相打架。这里用绝对角而不是 yaw_rate，PX4 航向环自带
    // 积分，稳态无差，也不会因为接触力矩产生长期漂移。
    if (result.setpoint && !result.yaw_rate) {
        // 低空分支在巡航/搜索段就用绝对角指向板心：绝对角走 PX4 MC_YAW_P
        // （实测 7.6°/s），比速率环（被压到 0.094 倍、实测 1.4°/s）快 5 倍。
        // 这样 12 m 巡航结束时 40° 的初始航向已经转到 90°，进撞段不再剩 16° 偏置。
        const bool low_nav_yaw = lowVisual() && (state_ == MissionState::kCruise || state_ == MissionState::kSearch) && strike_yaw_valid_;
        if (strike_yaw_valid_ && (state_ == MissionState::kStrike || state_ == MissionState::kRecoil || low_nav_yaw)) {
            const double yaw = low_nav_yaw
                ? std::atan2(strike_ned_.y - input.ins.p.y, strike_ned_.x - input.ins.p.x)
                : strike_yaw_ref_rad_;
            result.setpoint->has_yaw = true;
            result.setpoint->yaw = static_cast<float>(yaw);
        }
    }
    return result;
}

const char* toString(MissionState state) {
    switch (state) {
        case MissionState::kIdle:
            return "idle";
        case MissionState::kPreflight:
            return "preflight";
        case MissionState::kOffboard:
            return "offboard";
        case MissionState::kArming:
            return "arming";
        case MissionState::kTakeoff:
            return "takeoff";
        case MissionState::kCruise:
            return "cruise";
        case MissionState::kSearch:
            return "search";
        case MissionState::kStrike:
            return "strike";
        case MissionState::kPress:
            return "press";
        case MissionState::kRecoil:
            return "recoil";
        case MissionState::kReturnHome:
            return "return_home";
        case MissionState::kLanding:
            return "landing";
        case MissionState::kCompleted:
            return "completed";
        case MissionState::kAborted:
            return "aborted";
    }
    return "unknown";
}

const char* toString(MissionReason reason) {
    switch (reason) {
        case MissionReason::kNone:
            return "none";
        case MissionReason::kPreflightTimeout:
            return "preflight_timeout";
        case MissionReason::kStageTimeout:
            return "stage_timeout";
        case MissionReason::kSearchTimeout:
            return "search_timeout";
        case MissionReason::kStrikeTimeout:
            return "strike_timeout";
        case MissionReason::kPressContactLost:
            return "press_contact_lost";
        case MissionReason::kPressTimeout:
            return "press_timeout";
        case MissionReason::kMissionTimeout:
            return "mission_timeout";
        case MissionReason::kOperatorReturn:
            return "operator_return";
        case MissionReason::kManualTakeover:
            return "manual_takeover";
        case MissionReason::kLinkLost:
            return "link_lost";
        case MissionReason::kPoseInvalid:
            return "pose_invalid";
        case MissionReason::kOffboardLost:
            return "offboard_lost";
        case MissionReason::kUnexpectedDisarm:
            return "unexpected_disarm";
        case MissionReason::kCommandFailed:
            return "command_failed";
        case MissionReason::kSessionChanged:
            return "session_changed";
        case MissionReason::kNavigationReset:
            return "navigation_reset";
        case MissionReason::kEarlyContact:
            return "early_contact";
        case MissionReason::kInvalidTime:
            return "invalid_time";
    }
    return "unknown";
}

}  // namespace pure_uav::app::mission
