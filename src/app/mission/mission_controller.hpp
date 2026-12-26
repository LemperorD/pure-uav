#pragma once

#include "mission/mission_types.hpp"

#include <array>

namespace pure_uav::app::mission {

// 单线程调用；tick 不阻塞、不发 MAVLink、不读取设备、不分配内存。
class MissionController {
  public:
    // 非法/非有限参数抛出 std::invalid_argument，仅在构造时校验。
    explicit MissionController(MissionConfig config = {});
    MissionOutput tick(const MissionInput& input);
    // 只能在宿主已停止执行上一轮任务的输出后调用。
    void reset();
    // 宿主运行层检测到会话/定位基准变化或发送失败时，立即释放控制权。
    void cancel(MissionReason reason, double now_s);

    // 宿主注入实机/仿真相机内参及外参（未注入时默认兼容 640x360 仿真参数）。
    void setCameraModel(const guidance::flight::GuidanceCameraModel& cam);

    [[nodiscard]] MissionState state() const {
        return state_;
    }
    [[nodiscard]] MissionReason reason() const {
        return reason_;
    }
    [[nodiscard]] bool hasHome() const {
        return have_home_;
    }
    [[nodiscard]] Vec3 homeNed() const {
        return home_ned_;
    }

  private:
    void enter(MissionState state, double now_s);
    void abort(MissionReason reason, double now_s);
    void returnHome(MissionReason reason, const MissionInput& input);
    // 多轮撞击收尾：沿进场反方向短时后撤，再回起飞点降落。
    void finishMultiHit(const MissionInput& input);
    void pressReturn(MissionReason reason, const MissionInput& input);
    bool poseUsable(const MissionInput& input) const;
    bool targetUsable(const MissionInput& input) const;
    bool targetGeometryOk(const guidance::flight::GuidanceTargetSample& target) const;
    double estimateTargetRangeM(const guidance::flight::GuidanceTargetSample& target, const char** out_source = nullptr) const;
    bool computeTargetLosNed(const MissionInput& input, Vec3& los_ned) const;
    bool safeApproach() const;
    bool settled(const MissionInput& input, const Vec3& destination);
    bool requestDue(double now_s);
    // kLowVisual 分支：低空/碰撞几何、视觉确认与复检点。
    bool lowVisual() const;
    bool engageTargetUsable(const MissionInput& input) const;
    bool updateEngageConfirm(const MissionInput& input);
    Vec3 horizontalStrikeDir() const;
    Vec3 visualRecheckNed() const;
    Vec3 visualPushNed() const;
    // 末段视觉居中：用检测框 u/v 直接给机体系横向/垂向速度，绕开 EKF 漂移。
    bool visualCenteringVelocity(const MissionInput& input, Vec3& out) const;
    // 起撞瞬间用检测框 v/u 一次性标定高度/横向偏置（EKF 低空可偏 0.3 m）。
    void seedVisualAlignmentFromTrigger(const MissionInput& input);
    // 末段测距伺服：用检测框 range（失效时用框宽）+ 激光，替代 EKF 做最后 0.5 m。
    bool visualTerminalServo(const MissionInput& input, Vec3& cmd);
    // 复撞后撤点：以“实际水平距离”rehit_backoff_m 沿板法向的水平投影后退，
    // z 固定在板心高度（不跟着法向抬升，否则相机被抬到板顶以上）。
    Vec3 recoilTargetNed() const;
    MissionOutput output(const MissionInput& input, MissionState previous);

    MissionConfig config_;
    MissionState state_ = MissionState::kIdle;
    MissionReason reason_ = MissionReason::kNone;
    double entered_s_ = 0.0;
    double started_s_ = 0.0;
    double last_tick_s_ = -1.0;
    double settled_since_s_ = -1.0;
    double last_request_s_ = -1.0;
    double last_target_s_ = -1.0;
    double last_target_range_m_ = 0.0;
    double last_target_seen_s_ = -1.0;
    double last_target_u_px_ = 0.0;
    // 末段视觉测距的滤波值：检测框 range 有效时直接取，失效时用框宽 w_px 反算；
    // 视觉丢失后 0.6 s 内仍允许沿用，让最后几厘米靠惯性/激光收口。
    double visual_term_range_m_ = -1.0;
    double visual_term_seen_s_ = -1.0;
    // 起撞帧的 v 像素作为“板心在画面里的基准”：低空相机俯仰随机体姿态变，
    // 用绝对 180 会把机体压到板下；锁定触发帧的 v 等于锁定触发高度。
    double visual_v_ref_px_ = 180.0;
    bool has_visual_v_ref_ = false;
    // 末段画面 v 把板心对到 targetVCenterPx 时记下当时的 EKF p.z，作为“本轮的板高”。
    // search/recheck 用这个实测值，而不是配置里按 GT-home 推的标称高度：
    // 低空 EKF z 在板前会漂 0.5~0.7 m（20261209_214155 标称 0.545、实际到板 p.z≈1.22），
    // Recoil 再按标称 0.545 复检就会把机体抬高 0.5 m，复检必然丢目标。
    double visual_plate_z_ned_ = 0.0;
    bool has_visual_plate_z_ = false;
    double pose_invalid_since_s_ = -1.0;
    std::uint64_t last_target_boot_us_ = 0;
    unsigned confirmed_frames_ = 0;
    static constexpr unsigned kConfirmHitCapacity = 16;
    std::array<double, kConfirmHitCapacity> confirm_hit_times_s_{};
    unsigned confirm_hit_count_ = 0;
    bool have_home_ = false;
    bool strike_confirmed_ = false;
    bool strike_attempted_ = false;
    bool holding_after_loss_ = false;
    bool strike_aligned_ = false;
    bool strike_approach_latched_ = false;
    // latch 时的实测离板距离，作为压入段测距闭环的原点；<=0 表示当时没打在板上。
    double strike_range_ref_ = -1.0;
    // 下视测距的连续估计：激光有效帧直接取读数，无效帧用 EKF 的相对变化续推。
    // Gazebo 的 lidar 在贴板前 0.16 s 会把 scan 彻底停掉（20261207_153905：
    // scans 冻结在 1551、bad 一路涨到 641，range 冻在 5.511），恰好是最需要它的时刻。
    // EKF 的绝对值低空不可信（135838 偏低 0.30，153905 偏高 0.34，方向都不稳定），
    // 但 1.5 s 内的变化量可信，所以用它做增量、用最后一次激光读数做锚点。
    double range_est_m_ = -1.0;
    double range_anchor_range_m_ = -1.0;
    double range_anchor_z_m_ = 0.0;
    double range_anchor_t_s_ = -1.0;
    bool range_est_valid_ = false;
    // 低空翻倒保护：机体一旦压到板上沿/基座就会被打到 -80° 以上，油门饱和、
    // 姿态不可恢复，之后所有脱离/返航指令都是对着一个已经废掉的机体下发的。
    // 记录首次越界时刻，持续超过阈值就中止本次撞击，别白烧几十秒。
    double tilt_bad_since_s_ = -1.0;
    double strike_stall_since_s_ = -1.0;
    int hits_confirmed_ = 0;
    double last_hit_s_ = -1.0;
    // 首次合格命中的时刻，为 multi_hit_window_s 的计时起点。
    double first_hit_s_ = -1.0;
    // 连续撞击模式下单轮 strike 失败次数；用于区分“偶发丢目标”和“彻底撞不到”。
    int strike_miss_count_ = 0;
    // 下一轮是否跳过 standoff 对正、直接从后撤点压入（命中后走这条快路径）。
    bool rehit_direct_push_ = false;
    double strike_diag_last_s_ = -1.0;
    double push_diag_last_s_ = -1.0;
    double ram_diag_last_s_ = -1.0;
    double strike_align_since_s_ = -1.0;
    double visual_altitude_trim_m_ = 0.0;
    // 视觉横向偏置：u 像素误差算出的板宽方向修正，只叠到推进点/后撤点横向，不动法向速度。
    double visual_lateral_trim_m_ = 0.0;
    // 打空后先退回搜索点做一次视觉复校再重新进场；成功后清掉，不拖慢正常快循环。
    bool rehit_recheck_ = false;
    double recheck_diag_last_s_ = -1.0;
    // kLowVisual：复检点的到位时刻 / 首次重新检测到板的时刻。
    double visual_recheck_arrived_s_ = -1.0;
    double visual_recheck_detect_s_ = -1.0;
    // 连续打空轮数；只有连空两轮才值得花约 5 s 回搜索点做一次视觉复校。
    int consecutive_miss_ = 0;
    // 最近一次机头对正成功时的 u 像素值；复校时用 u - 该值判断板在画面里偏了多少，
    // 这样偏航安装偏置和“对正死区”都被消掉，只剩横向位置差。
    double strike_align_u_ref_px_ = 455.0;
    bool has_strike_align_u_ref_ = false;
    // 对正之后是否又下发过 yaw 指令；下发过就说明机头朝向变了，复校的 u 不再等价于横向位置。
    bool yaw_cmd_since_align_ = false;
    bool retreat_mode_ = false;
    bool press_exit_mode_ = false;
    bool press_recover_ = false;
    double press_start_s_ = -1.0;
    double press_last_tick_s_ = -1.0;
    double press_contact_s_ = 0.0;
    double press_contact_run_s_ = 0.0;
    double press_reapply_s_ = 0.0;
    double press_last_contact_s_ = -1.0;
    double press_recover_start_s_ = -1.0;
    unsigned press_episode_count_ = 0;
    unsigned press_recover_count_ = 0;
    Vec3 press_recover_ned_;
    Vec3 press_exit_ned_;
    double yaw_rate_cmd_rps_ = 0.0;
    bool yaw_scan_active_ = false;
    double yaw_scan_last_s_ = -1.0;
    double yaw_scan_dir_ = 1.0;
    double yaw_scan_accum_rad_ = 0.0;
    Vec3 home_ned_;
    Vec3 takeoff_ned_;
    Vec3 cruise_ned_;
    Vec3 return_ned_;
    Vec3 search_ned_;
    Vec3 strike_ned_;
    Vec3 strike_push_ned_;
    Vec3 strike_standoff_ned_;
    Vec3 strike_dir_ned_;
    // 撞板/后撤段的锁定偏航（rad，NED，0=北）。由板面法向在预检阶段算出：
    // 机头必须沿法向指向板心，否则两条滑橇（横向 ±61.8 mm，板半宽 67.5 mm）
    // 只有 5.5 mm 边距，偏航 7° 就会单侧擦边并放大偏航。
    double strike_yaw_ref_rad_ = 0.0;
    bool strike_yaw_valid_ = false;
    Vec3 loss_hold_ned_;
    Vec3 retreat_dir_;

    // 相机内参/外参（默认兼容 640x360 仿真；调用 setCameraModel() 后切换为 AR0234 960x600 标定）。
    double cam_width_ = 640.0;
    double cam_height_ = 360.0;
    double cam_fx_ = 465.741;
    double cam_fy_ = 510.0;
    double cam_cx_ = 320.0;
    double cam_cy_ = 180.0;
    std::array<double, 9> cam_R_body_cam_ = {0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0};

    // kSafeApproach 真机安全靠近状态。
    double approach_range_filt_m_ = -1.0;
    double approach_last_seen_s_ = -1.0;
    std::uint64_t approach_last_target_boot_us_ = 0;
    unsigned approach_jump_count_ = 0;
    double approach_hover_elapsed_s_ = 0.0;
    double approach_last_tick_s_ = -1.0;
    double approach_diag_last_s_ = -1.0;
    Vec3 approach_hold_ned_{};
    bool has_approach_hold_ = false;
};

}  // namespace pure_uav::app::mission
