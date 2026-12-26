#pragma once

#include <cstdint>
#include <optional>

#include "guidance_flight_types.hpp"
#include "msg.hpp"

namespace pure_uav::app::mission {

// 任务层只决定阶段和控制权，制导律仍由 guidance 模块负责。
enum class MissionState : std::uint8_t {
    kIdle,
    kPreflight,
    kOffboard,
    kArming,
    kTakeoff,
    kCruise,
    kSearch,
    kStrike,
    kPress,
    kRecoil,
    kReturnHome,
    kLanding,
    kCompleted,
    kAborted,
};

enum class MissionReason : std::uint8_t {
    kNone,
    kPreflightTimeout,
    kStageTimeout,
    kSearchTimeout,
    kStrikeTimeout,
    kPressContactLost,
    kPressTimeout,
    kMissionTimeout,
    kOperatorReturn,
    kManualTakeover,
    kLinkLost,
    kPoseInvalid,
    kOffboardLost,
    kUnexpectedDisarm,
    kCommandFailed,
    kInvalidTime,
    kSessionChanged,
    kNavigationReset,
    kEarlyContact,
};

// 边沿请求，由宿主异步执行。不要在 tick/VIO 发布线程等待 COMMAND_ACK。
enum class FlightRequest : std::uint8_t { kNone, kOffboard, kArm, kLand };

// 目标确认方式。kVisual 保持现有“搜索/YOLO 确认后进 strike”；kKnownPose 用于
// 静态且位姿已知的目标（例如基地中央倾斜装甲板），不等待检测，到已知进场点后直接压入。
enum class TargetMode : std::uint8_t { kVisual, kKnownPose };

// 末端撞击/接近方式。
//   kStandoff：原流程，沿板法向退到 standoff 点 → 视觉对正（1 s 超时兜底）→ 法向压入。
//   kLowVisual：低空视觉直接撞击。巡航即在板心高度、机头用绝对角指向板心；
//               检测到板且置信度达标就从当前位置水平撞向板面；撞后水平后撤到复检点，
//               重新检测到板再撞下一轮。不设对正冻结，视觉横向修正全程有效。
//   kSafeApproach：真机安全接近模式（无深度相机/AR0234 双目 VIO）。
//                  纯视觉检测装甲板 + 框宽反算距离（或深度测距），沿视线慢速接近到
//                  板前安全距离（approach_standoff_m）悬停指定时长后自动返航降落，不撞板。
enum class EngageMode : std::uint8_t { kStandoff, kLowVisual, kSafeApproach };

struct MissionConfig {
    double takeoff_height_m = 1.5;  // 相对起飞点的正高度；NED 目标 z = home.z - height。
    double position_tolerance_m = 0.20;
    double settled_speed_mps = 0.20;
    double settle_time_s = 0.50;
    double pose_max_age_s = 0.20;
    double target_max_age_s = 0.20;
    double target_max_range_m = 4.0;  // 仿真场地里 8~10 m 处的红色物体容易被误检成装甲；只接受进场段近距离目标。
    double target_lost_timeout_s = 0.50;
    double min_target_confidence = 0.60;
    int target_class = -1;  // -1 接受全部类别；与检测配置约定保持一致。
    unsigned target_confirm_frames = 3;
    // 非零时改用滑动窗口计数：窗口内累计 target_confirm_frames 次命中即可确认，
    // 允许检测短暂丢帧；0 保持原来的“连续帧”语义。
    double target_confirm_window_s = 0.0;
    double preflight_timeout_s = 10.0;
    double setup_timeout_s = 10.0;
    double takeoff_timeout_s = 15.0;
    double search_timeout_s = 30.0;
    double strike_timeout_s = 5.0;
    double return_timeout_s = 20.0;
    double landing_timeout_s = 20.0;
    double mission_timeout_s = 120.0;
    double request_retry_s = 1.0;
    // 可选辅助航点：相对起飞点的 NED 偏移 (x=北, y=东)。全为 0 时退化为
    // “起飞点上方搜索”，与原有单点任务完全一致。
    double search_north_m = 0.0;
    double search_east_m = 0.0;
    // 搜索点相对起飞点的高度；0 表示与 takeoff_height_m 相同，负值表示低于起飞点。
    double search_altitude_m = 0.0;
    // 视觉确认后的末端撞板点（相对起飞点的 NED 偏移）。用于相机贴近丢框后
    // 继续沿已知静止装甲板压进去；x=北, y=东。
    double strike_north_m = 0.0;
    double strike_east_m = 0.0;
    double strike_altitude_m = 0.0;
    // 目标确认方式；默认保持视觉搜索，基地中央倾斜板用 kKnownPose。
    TargetMode target_mode = TargetMode::kVisual;
    // 末端撞击方式；kLowVisual 是“低空视觉直接撞击 + 撞后复检再撞”的新分支。
    EngageMode engage_mode = EngageMode::kStandoff;
    // kLowVisual：只在目标距离小于该值时才允许起撞，避免从 5 m 外以 0.3 m/s 慢慢蹭过去。
    double visual_engage_range_m = 3.0;
    // kLowVisual：撞点取“板心向后退 front_offset_m”的机体中心位置。机体前表面在
    // 重心前方约 0.177 m，0.20 让前表面压进板面约 2 cm。
    double visual_front_offset_m = 0.20;
    // kLowVisual：撞点相对板心的高度偏置（NED 向上为正）。机体滑橇在重心下方，
    // 水平撞 27.5° 斜面时接触点偏下，需要把瞄准点抬高一点才能落在板心。
    double visual_contact_height_bias_m = 0.04;
    // kLowVisual：撞点在水平方向再压进板面的深度（m）；只影响位置目标，不加速度前馈。
    double visual_press_depth_m = 0.02;
    // 装甲板视觉宽度（m）：深度失效时用检测框宽度 w_px 反算距离
    // （r ≈ fx * width / w_px）。基地中央板可视宽度约 0.135 m。
    double visual_plate_width_m = 0.135;
    // kLowVisual：远段接近速度（>0.60 m）与近段撞击速度（<=0.60 m）。
    double visual_approach_speed_mps = 0.80;
    double visual_strike_speed_mps = 0.30;
    // kLowVisual：撞后水平后撤到“板心正前方该距离”的复检点，在那里重新跑目标检测。
    // 0.90 与历史搜索点（板前 0.85 m、板心高度）同量级，是相机能稳定看到板的位置。
    double visual_recheck_backoff_m = 0.90;
    // 复检点到位后，等待检测连续可用的时间；超时未检测到就回搜索点重捕。
    double visual_recheck_timeout_s = 1.20;
    // 复检点最多等多久到位（超时后即使没完全到位也允许起下一轮）。
    double visual_recheck_arrive_timeout_s = 2.50;
    // 撞后脱离板面的纯上升时长（接触 token 有约 0.3 s 延迟，先拔出来再水平后撤）。
    double visual_detach_hold_s = 0.30;
    double visual_detach_climb_mps = 0.60;
    // kLowVisual：复检点重新捕获到目标后，连续多少帧才算确认（避免单帧误检起撞）。
    unsigned visual_recheck_confirm_frames = 2;

    // 机体/相机几何：用于把“板框在画面中的位置”换算成机体高度修正。
    // x500 占位值；换成真机模型后按实际相机光心到机体装甲面的高度改。
    double camera_height_above_body_m = 0.235;
    // 相机光心相对机体中心/碰撞中心的三轴偏置（机体系 FRD：前/右/下）。
    // x500 占位值；换成真机模型后按实际相机光心改。ROI 投影用这三个量。
    double camera_forward_offset_m = 0.0;
    double camera_lateral_offset_m = 0.0;
    // 已知装甲板 ROI 的边长（像素）；0 表示关闭 ROI，检测回退全帧。
    double roi_size_px = 0.0;
    // 超过这个距离不再用 ROI（远处框太小，ROI 放大也救不回）。
    double roi_max_range_m = 6.0;
    // 相机横向安装偏置造成的像素偏置；相机光心在机体中心右侧为正，补偿取负。
    double strike_align_u_offset_px = -7.0;
    // 垂直像素误差 -> 高度修正量（m/px，每个控制拍）。
    double strike_vertical_gain_m_per_px = 0.0003;
    // 视觉高度修剪的绝对值上限（m）。
    double strike_altitude_trim_limit_m = 0.10;
    // 横向（板宽方向，约等于 NED 北向）像素误差 -> 推进点横向偏置（m/px）。
    // u 误差为正表示板在画面右侧，此时需要把推进点往南挪，故符号在控制器里取负。
    double strike_lateral_gain_m_per_px = 0.0008;
    // 横向偏置上限（m）；板半宽 0.0675 m，0.08 覆盖到板边即可，超过说明该复校了。
    double strike_lateral_trim_limit_m = 0.08;
    // 开环横向偏置（m，NED 北向为正）：机身滑橇/机臂不在重心正下方，按重心压到板心
    // 时接触点会沿板面固定偏一侧（实测 u 稳定偏 +16~+21 mm、north 无偏移，属结构偏置）。
    // 闭环 gain 对结构偏置无效（没有误差可收敛，四轮实测 2/6/3/2 击），故用常值抵消。
    // 负值 = 推进点往南挪；符号需实测确认（偏置翻倍说明符号反了）。
    double strike_lateral_bias_m = 0.0;
    // 末段沿板法向的压入速度；默认保持与 guidance 的 terminal_speed_mps 一致的 0.8 m/s。
    double strike_speed_mps = 0.8;
    // 末段（dist < 0.30 m）压入速度放大系数：press_speed = strike_speed*(1+boost*t)。
    // 实测合格线附近 J 只有 0.10~0.14 N·s，卡在 0.15 门限下；根因是末段水平速度
    // 只有 0.46~0.48 m/s，法向分量 0.21~0.22 m/s。boost 从 0.6 提到 2.0 可把
    // 接触前的水平速度拉到 ~0.8 m/s，法向 ~0.37 m/s。只在最后 0.3 m 生效，
    // 不改进场速度，也不影响 episode 数量。
    double strike_press_boost = 0.6;
    // 已知装甲板内法向（从板外指向板面）在 NED 水平面的分量；两项都为 0 时退回“搜索点→板中心”方向。
    // 这是让机身正对板面、避免斜撞滑走的关键；不填会保留旧的斜向进场。
    double strike_normal_north_m = 0.0;
    double strike_normal_east_m = 0.0;
    // NED 向下分量；基地中央倾斜板需要约 0.887，旧竖直板保持 0 即可完全兼容。
    double strike_normal_down_m = 0.0;
    // 进场前先飞到板面法向线上距板 standoff 的点，再沿法向压入；避免从搜索点斜着切进去。
    double strike_standoff_m = 0.80;
    // 低空高度基准切换到下视测距：standoff 处机体到板面的目标距离（m）。
    // 低空时气压计被旋翼下洗抬高，EKF 的 z 比真值低约 0.30 m，位置环会据此
    // 多下降 0.30 m，正好砸在板上沿（1.141 m）把机体掀翻（20261207_135838 实测
    // pitch -86°、油门 100% 卡死）。测距不受下洗影响，低空只用它做垂直基准。
    double strike_range_standoff_m = 0.40;
    // 压到板心时同一条测距的目标值。机体下表面到板面约半个机身高，留 0.06 m
    // 不让测距落进 0.03 m 的量程死区。
    double strike_range_center_m = 0.06;
    // 压入段测距闭环的实际控制量：从 latch 时的实测离板距离再往板面压多少（m）。
    // 用相对量而非绝对目标，避开激光安装高度/机体姿态带来的绝对偏移。
    double strike_range_descent_m = 0.14;
    // 测距低于这个值就认为已经贴到板面，垂直通道改为只允许上升，防止压穿。
    double strike_range_contact_m = 0.10;
    // standoff 阶段激光打的是地面（机体还在板外，板只覆盖 east 12.49~12.62），
    // 此时 range ≈ 机体离地高度（20261207_131003 标定：wz 1.226 ↔ range 1.261）。
    // standoff 世界高度 1.48 m 对应 range 约 1.48~1.52，取 1.48 作为远场闭环目标，
    // 让 standoff 段也不再依赖低空偏差 ±0.35 m 的 EKF。
    double strike_range_ground_m = 1.48;
    // 首次合格接触后持续顶压的时长；0 表示关闭，保持原来的“撞一次即返航”行为。
    double press_duration_s = 0.0;
    // 顶压时位置目标压入板面的深度。超过机体可用推力后会饱和，不能盲目加大。
    double press_depth_m = 0.08;
    // 顶压时沿板法向的速度前馈；0 表示只靠位置环压入。
    double press_forward_speed_mps = 0.08;
    // 顶压目标相对板中心的高度偏移（正值抬高，降低扫到底座的概率）。
    double press_altitude_offset_m = 0.03;
    // 顶压会话的墙钟上限；0 表示 press_duration_s + 10 s。
    // 防止接触反复丢失后无限重试，但不应抢占 contact_time 的达标判断。
    double press_wall_timeout_s = 0.0;
    // 接触丢失超过该时长后进入恢复。
    double press_contact_loss_timeout_s = 0.35;
    // 接触丢失后先沿板法向反向后撤的距离。
    double press_recover_backoff_m = 0.40;
    // 后撤后重新压入的最大等待时间。
    double press_recover_timeout_s = 1.00;
    // 后撤完成后给位置环重新贴板的时间窗口；窗口内不因“暂时无接触”再次后撤。
    double press_reapply_timeout_s = 5.00;
    // 顶压结束后先沿法向反向后撤的距离，到位后再回起飞点。
    double press_exit_backoff_m = 0.80;
    // 后撤卡死判定：进入 Recoil 超过该时长、且离板心仍小于半径，就判定被结构卡住。
    double recoil_stuck_timeout_s = 2.0;
    double recoil_stuck_radius_m = 0.30;
    // 命中后退让点的抬升量：必须先离开板面再水平后撤，否则会沿板面刮住。
    double press_exit_climb_m = 0.55;
    // 脱离开板面的时间预算：够飞完 backoff+climb 即可，超时后交给返航点。
    double press_exit_timeout_s = 4.0;
    // 脱离段先用纯垂直速度指令拉起来，再交给位置环后撤。
    double press_exit_climb_hold_s = 1.20;
    double press_exit_climb_speed_mps = 1.20;
    // 允许的最大接触恢复次数和接触 episode 数；0 表示不限制。
    int press_max_recover_count = 2;
    int press_max_episodes = 3;
    // 搜索阶段原地偏航扫描：目标不在画面中心时，用小的 yaw_rate 转动；
    // 没有检测到目标时按 search_yaw_sweep_rad 来回扫。
    double search_yaw_rate_rps = 0.25;
    double search_yaw_gain_rps_per_px = 0.0012;
    double search_yaw_deadband_px = 35.0;
    double search_yaw_center_u_px = 320.0;
    double search_yaw_sweep_rad = 0.90;
    // 目标短暂丢帧时先停扫保持机头，不要立刻进入开环扫描；0 表示关闭。
    double search_yaw_candidate_hold_s = 0.0;
    // 看到目标后追踪时的 yaw 限速；0 表示沿用 search_yaw_rate_rps。
    double search_yaw_candidate_rate_rps = 0.0;
    // 撞板确认后先零速保持一小段时间，让物理反弹可见；再沿进场反方向后撤。
    double impact_hold_s = 0.8;
    // 撞板确认后沿进场反方向后撤的距离，随后回起飞点降落。
    double retreat_distance_m = 2.5;
    // 撞后后撤速度；用速度指令短时后撤，再交给飞控 LAND，避免位置指令追着
    // 撞击后可能漂移的 EKF 位置跑出场地。
    double retreat_speed_mps = 1.0;
    // 多轮撞击：合格接触达到该次数才算完成；1 表示撞一次就返航；0 表示不限次数。
    int multi_hit_count = 1;
    // 每轮撞击后沿板法向反向外撤的距离；距离短才能做到短时间连续撞。
    double rehit_backoff_m = 0.45;
    // 外撤速度；配合距离决定一轮间隔（0.45 m / 0.6 m/s ≈ 0.75 s）。
    double rehit_backoff_speed_mps = 0.6;
    // 外撤到位后的稳定等待，再重新对正进入下一轮。
    double rehit_settle_s = 0.30;
    // 外撤阶段最长时间；超时不再等稳定，直接进下一轮，避免卡在后撤里。
    double rehit_backoff_timeout_s = 2.00;
    // 两轮撞击之间的接触信号屏蔽窗，防止同一段接触被重复计为多次命中。
    double rehit_confirm_guard_s = 0.40;
    // 连续撞击时间窗（秒）：从首次合格命中开始计时，窗口内不限次数地反复撞，
    // 到时停止撞击并返航。0 表示不启用时间窗，只按 multi_hit_count 计次。
    double multi_hit_window_s = 0.0;
    double cruise_timeout_s = 20.0;
    // 仿真/无 VIO 时允许用飞控本地位置作为任务导航源；预检仍要求本地位置新鲜。
    bool navigation_px4_fallback = false;
    // 无原生深度流（如 AR0234 双目 UVC）时允许用标定内参 fx * visual_plate_width_m / w_px 估算目标距离。
    bool allow_bbox_range = false;
    // ---- kSafeApproach 真机安全靠近参数（只靠近悬停，绝不撞板）----
    double approach_standoff_m = 1.20;          // 停在装甲板前的安全水平距离 (m)，硬下限 0.50 m
    double approach_hover_s = 5.0;              // 到达安全距离后的稳定悬停时长 (s)，达标后自动返航降落
    double approach_speed_mps = 0.35;           // 靠近装甲板的最大水平速度 (m/s)
    double approach_backoff_speed_mps = 0.25;   // 过近时主动后退的最大速度 (m/s)
    double approach_tolerance_m = 0.20;         // 判定“已到安全距离”的距离容差 (m)
    double approach_max_travel_m = 4.0;         // 相对起飞点的最大水平活动半径（安全电子围栏，m）
    double approach_min_height_m = 0.50;        // 相对起飞点的最低安全高度 (m)
    double approach_max_height_m = 2.20;        // 相对起飞点的最高安全高度 (m)
    bool approach_track_altitude = true;        // true=缓慢跟随板心高度（限在安全高度区间内）；false=严格保持起飞高度
};

struct MissionInput {
    // 全部 *_time_s 与 now_s 使用同一个主机 steady_clock 原点，单位秒。
    // 时间戳必须来自采样时刻映射，不能每次读缓存时重新盖章。
    double now_s = 0.0;
    bool start_requested = false;  // 仅 Idle 接受；终态需显式 reset 后重启。
    bool return_requested = false;
    bool manual_takeover = false;  // 立即释放控制权。
    bool command_failed = false;   // 宿主报告发送失败或明确的命令拒绝。
    bool fcu_connected = false;    // 宿主须检查心跳新鲜度。
    bool armed = false;
    bool offboard = false;
    bool landed = false;                 // 来自飞控落地状态，不能用高度接近零代替。
    bool preflight_ready = false;        // 定位/电量/人工启动条件等整机自检结果。
    bool offboard_stream_ready = false;  // 宿主确认实际成功发送的 setpoint 预热流达标。
    bool guidance_ready = false;         // 相机标定、测距、制导端口和配置均已就绪。
    bool strike_confirmed = false;       // 撞击传感器/裁判/仿真事件；距离小不等于撞击成功。
    bool armor_contact_active = false;   // 当前是否仍与装甲板保持接触；用于持续顶压恢复。

    guidance::flight::GuidanceInsSample ins;
    double pose_time_s = -1.0;
    guidance::flight::GuidanceTargetSample target;
    double target_time_s = -1.0;
};

struct MissionOutput {
    MissionState state = MissionState::kIdle;
    MissionReason reason = MissionReason::kNone;
    FlightRequest request = FlightRequest::kNone;
    std::optional<GuidanceCmd> setpoint;
    // 搜索阶段原地偏航：与 setpoint 二选一；由飞行端口单独发送，不改 GuidanceCmd 契约。
    std::optional<float> yaw_rate;
    // yaw_rate 有效时的位置保持点（搜索点，不是当前可能被吹偏的位置）。
    Vec3 yaw_hold_ned;
    bool run_guidance = false;    // 本拍由 GuidanceLoop::run_once() 独占指令出口。
    bool reset_guidance = false;  // 进入 Strike 的首拍；先重置制导记忆，再运行。
    bool state_changed = false;
    bool strike_confirmed = false;
    // 持续顶压调试量：累计接触时间、会话墙钟时间、接触 episode 数和当前接触状态。
    // press_elapsed_s 现在是“有效接触累计时间”，不是进入 Press 的墙钟时间。
    double press_elapsed_s = 0.0;
    double press_wall_s = 0.0;
    unsigned press_episode_count = 0;
    unsigned press_recover_count = 0;
    bool press_contact_active = false;
};

const char* toString(MissionState state);
const char* toString(MissionReason reason);

}  // namespace pure_uav::app::mission
