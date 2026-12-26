#include "glue/mission_service.hpp"

#include <cstdio>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <utility>

#include "pose_gate.hpp"
#include "quat.hpp"

namespace pure_uav::app {
namespace {
bool contactStateActive(const std::string& path) {
    if (path.empty()) {
        return false;
    }
    namespace fs = std::filesystem;
    if (!fs::exists(path)) {
        return false;
    }
    // watcher 每隔约 50 ms 刷新 0/1；文件过旧按断开处理，避免 watcher 退出后仍持续压板。
    const auto age = fs::file_time_type::clock::now() - fs::last_write_time(path);
    if (age > std::chrono::milliseconds(500)) {
        return false;
    }
    std::ifstream input(path);
    int value = 0;
    if (!(input >> value)) {
        return false;
    }
    return value != 0;
}
}  // namespace

MissionService::MissionService(IVIO& vio, Communicator& comm, mission::RuntimeConfig config, GuidanceAppParams guidance, CameraCalibration camera, PreflightConfig preflight, int heartbeat_max_age_ms, int navigation_max_age_ms, bool detection_enabled, std::string strike_contact_file, MissionPortOptions port_options)
    : vio_(vio), comm_(comm), config_(config), navigation_max_age_ms_(navigation_max_age_ms), contact_state_path_(strike_contact_file.empty() ? std::string{} : strike_contact_file + ".state"),
      camera_model_(guidance.loop.cam), target_adapter_(std::move(camera)), flight_(comm, config.mission.pose_max_age_s, heartbeat_max_age_ms, preflight, port_options),
      guidance_(std::move(guidance)), runtime_(config, flight_, &guidance_) {
    runtime_.setCameraModel(camera_model_);
    if (detection_enabled && !channel_.open()) {
        throw std::runtime_error("cannot open mission target channel");
    }
    if (detection_enabled && !roi_channel_.open()) {
        throw std::runtime_error("cannot open mission ROI channel");
    }
}
MissionService::~MissionService() {
    stop();
}
int MissionService::targetPublisherFd() const {
    return channel_.publisherFd();
}
int MissionService::roiReceiverFd() const {
    return roi_channel_.receiverFd();
}
bool MissionService::guidanceReady() const {
    return guidance_.ready();
}
void MissionService::stop() {
    runtime_.stop();
}
void MissionService::publishRoi(std::int64_t now_ns) {
    if (roi_channel_.publisherFd() < 0 || config_.mission.roi_size_px <= 0.0) {
        return;
    }
    MissionRoiPacket packet;
    packet.stamp_ns = now_ns;
    static std::int64_t last_roi_log_ns = 0;
    auto logInvalid = [&](const char* reason) {
        if (now_ns - last_roi_log_ns >= 2'000'000'000LL) {
            last_roi_log_ns = now_ns;
            std::fprintf(stderr, "[ROI] invalid: %s (u=%.0f v=%.0f range=%.2f z_cam=%.2f)\n",
                         reason, roi_dbg_u_, roi_dbg_v_, roi_dbg_range_, roi_dbg_z_cam_);
        }
    };
    auto publishInvalid = [&](const char* reason) {
        packet.valid = 0;
        roi_channel_.publish(packet);
        logInvalid(reason);
    };

    const auto& input = runtime_.lastInput();
    if (config_.mission.roi_size_px <= 0.0 || !camera_model_.valid() || camera_model_.width <= 0 || camera_model_.height <= 0 || !runtime_.hasHome() || !input.ins.has_position || !input.ins.has_attitude) {
        publishInvalid("config/camera/home/ins");
        return;
    }
    const Vec3 home = runtime_.homeNed();
    // 高度必须与 mission_controller 一致：控制器用 home_ned_.z - altitude，
    // 这里原来写成 home.z + altitude，目标点会跑到飞机头顶约 1 m 的空中，
    // 相机始终看不到，ROI 只报 behind camera。
    const Vec3 target{home.x + config_.mission.strike_north_m, home.y + config_.mission.strike_east_m, home.z - config_.mission.strike_altitude_m};
    // 相机光心在机体系 FRD 的安装偏置：前、右、上（FRD 的 z 向下，所以高度取负）。
    const Vec3 camera_offset_body{config_.mission.camera_forward_offset_m, config_.mission.camera_lateral_offset_m, -config_.mission.camera_height_above_body_m};
    const Vec3 camera_ned = input.ins.p + quat_rotate_vec(input.ins.q, camera_offset_body);
    const Vec3 target_from_camera_ned = target - camera_ned;
    const double range = norm(target_from_camera_ned);
    roi_dbg_range_ = range;
    roi_dbg_z_cam_ = 0.0;
    roi_dbg_u_ = 0.0;
    roi_dbg_v_ = 0.0;
    if (!(range > 0.15) || range > config_.mission.roi_max_range_m) {
        // 诊断：盲轮（detected=0、seen=0 全程）时 range 会固定在 12.5 左右，
        // 而控制器同时报 dp=0.06 已到搜索点。两边用的是同一个 ins.p，所以差异
        // 只能来自 home：ROI 用 runtime_.homeNed()，控制器用 home_ned_。
        // 打出三者即可判定是否 home 不一致。
        static std::int64_t last_range_dbg_ns = 0;
        if (now_ns - last_range_dbg_ns >= 2'000'000'000LL) {
            last_range_dbg_ns = now_ns;
            std::fprintf(stderr,
                         "[ROI] range-dbg home=(%.2f,%.2f,%.2f) p=(%.2f,%.2f,%.2f) target=(%.2f,%.2f,%.2f) range=%.2f max=%.1f\n",
                         home.x, home.y, home.z, input.ins.p.x, input.ins.p.y, input.ins.p.z,
                         target.x, target.y, target.z, range, config_.mission.roi_max_range_m);
        }
        publishInvalid("range");
        return;
    }
    const Vec3 target_from_camera_body = quat_rotate_vec_inv(input.ins.q, target_from_camera_ned);
    const double* R = camera_model_.R_body_cam;
    // R_body_cam 是 cam→body；这里要 body→cam，所以用转置。
    const Vec3 target_from_camera_cam{R[0] * target_from_camera_body.x + R[3] * target_from_camera_body.y + R[6] * target_from_camera_body.z,
                                      R[1] * target_from_camera_body.x + R[4] * target_from_camera_body.y + R[7] * target_from_camera_body.z,
                                      R[2] * target_from_camera_body.x + R[5] * target_from_camera_body.y + R[8] * target_from_camera_body.z};
    if (!(target_from_camera_cam.z > 0.10) || !std::isfinite(target_from_camera_cam.x) || !std::isfinite(target_from_camera_cam.y)) {
        publishInvalid("behind camera");
        return;
    }
    const double u = camera_model_.fx * target_from_camera_cam.x / target_from_camera_cam.z + camera_model_.cx;
    const double v = camera_model_.fy * target_from_camera_cam.y / target_from_camera_cam.z + camera_model_.cy;
    roi_dbg_u_ = u;
    roi_dbg_v_ = v;
    roi_dbg_z_cam_ = target_from_camera_cam.z;
    // 允许目标略微越出视场：机头没完全对准时 ROI 贴边发布，检测仍能在边缘找到板；
    // 只有偏出半幅以上才判失效，避免整帧盲搜。
    const double margin_x = 0.35 * camera_model_.width;
    const double margin_y = 0.35 * camera_model_.height;
    if (!std::isfinite(u) || !std::isfinite(v) || u < -margin_x || v < -margin_y || u >= camera_model_.width + margin_x || v >= camera_model_.height + margin_y) {
        publishInvalid("outside image");
        return;
    }
    const int size = static_cast<int>(std::lround(config_.mission.roi_size_px));
    if (size < 64 || size > camera_model_.width || size > camera_model_.height) {
        publishInvalid("roi size");
        return;
    }
    const int x = std::clamp(static_cast<int>(std::lround(u)) - size / 2, 0, camera_model_.width - size);
    const int y = std::clamp(static_cast<int>(std::lround(v)) - size / 2, 0, camera_model_.height - size);
    packet.valid = 1;
    packet.x = x;
    packet.y = y;
    packet.w = size;
    packet.h = size;
    roi_channel_.publish(packet);
    // 成功也要留痕：核对 ROI 是否真的框在装甲板附近（画面中心 cx/cy 应约为 320/180）。
    if (now_ns - last_roi_log_ns >= 2'000'000'000LL) {
        last_roi_log_ns = now_ns;
        std::fprintf(stderr, "[ROI] ok x=%d y=%d w=%d h=%d u=%.0f v=%.0f range=%.2f z_cam=%.2f\n", x, y, size, size, u, v, range, target_from_camera_cam.z);
    }
}
const mission::RuntimeStatus& MissionService::tick(bool return_requested, bool manual_takeover, bool strike_confirmed) {
    // 持锁到 Runtime 最终发送，VIO 重建不能越过本拍的检查和串口写。
    auto publication = vio_.publication();
    const auto& snapshot = publication.snapshot();
    mission::RuntimeSignals signals;
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    signals.now_s = static_cast<double>(now_ns) * 1e-9;
    if (config_.mission.navigation_px4_fallback) {
        // 仿真/无 VIO：导航源用飞控本地位置；Preflight 已检查本地位置新鲜度。
        signals.navigation_ready = comm_.isConnected();
        signals.navigation_generation = 0;
    } else {
        signals.navigation_generation = publication.generation();
        PoseGateContext gate;
        gate.publishable = publication.publishable();
        gate.clock_valid = publication.clockValid();
        gate.timebase_generation = publication.generation();
        gate.connected = comm_.isConnected();
        gate.session = comm_.reconnectCount();
        gate.now_ns = now_ns;
        gate.max_age_ms = navigation_max_age_ms_;
        signals.navigation_ready = vio_.running() && poseGateReason(snapshot, gate) == PoseGateReason::allow;
    }
    signals.start_requested = signals.navigation_ready;
    signals.return_requested = return_requested;
    signals.manual_takeover = manual_takeover;
    signals.strike_confirmed = strike_confirmed;
    signals.armor_contact_active = contactStateActive(contact_state_path_);
    const auto target_max_age_ns = static_cast<int64_t>(config_.mission.target_max_age_s * 1e9);
    channel_.latest(target_, now_ns, target_max_age_ns);
    uint64_t target_boot_us = 0;
    const bool target_fresh = target_.captured_ns > 0 && target_.captured_ns <= now_ns && now_ns - target_.captured_ns <= target_max_age_ns;
    bool target_time_ok = false;
    if (target_fresh) {
        if (config_.mission.navigation_px4_fallback) {
            // 飞控本地位置模式下不依赖 VIO 时间基；boot_us 只用于去重/排序，用主机单调时间即可。
            target_boot_us = static_cast<uint64_t>(target_.captured_ns) / 1000;
            target_time_ok = target_boot_us > 0;
        } else {
            target_time_ok = publication.hostToFcuUs(target_.captured_ns, target_boot_us);
            if (!target_time_ok && target_.captured_ns > 0) {
                // AR0234 相机内置 IMU 模式下，若飞控 HIGHRES_IMU 时钟映射尚未就绪，
                // 退回主机单调微秒并交由 MissionRuntime 以最新 PX4 位姿时间基平移，避免静默丢目标。
                target_boot_us = static_cast<uint64_t>(target_.captured_ns) / 1000;
                target_time_ok = target_boot_us > 0;
                signals.target_boot_needs_anchor = target_time_ok;
            }
        }
    }
    if (target_time_ok) {
        guidance::flight::GuidanceTargetSample target;
        if (target_adapter_.make(target_, target_boot_us, target)) {
            signals.target = target;
            signals.target_time_s = static_cast<double>(target_.captured_ns) * 1e-9;
            // 台架 --no-send 或地面预检时每秒打印一次视觉检测与估算距离，便于上桨前手拿装甲板核对测距/方向。
            static std::int64_t last_vision_log_ns = 0;
            const auto st = runtime_.status().mission.state;
            const bool bench_diag = (!config_.send_enabled || st == mission::MissionState::kIdle || st == mission::MissionState::kPreflight) &&
                                    (config_.mission.engage_mode == mission::EngageMode::kSafeApproach || config_.mission.allow_bbox_range);
            if (bench_diag && target.present && now_ns - last_vision_log_ns >= 1'000'000'000LL) {
                last_vision_log_ns = now_ns;
                const double r_st = (target.has_range && target.range_m > 0.0) ? target.range_m : -1.0;
                const double r_bx = (camera_model_.valid() && target.w_px > 5.0) ? (camera_model_.fx * config_.mission.visual_plate_width_m / target.w_px) : -1.0;
                const char* src = "none";
                if (r_st > 0.0 && r_bx > 0.0) {
                    const double abs_diff = std::abs(r_st - r_bx);
                    const double rel_diff = abs_diff / std::max(r_st, r_bx);
                    src = (abs_diff > 0.65 && rel_diff > 0.50) ? "mismatch" : "stereo";
                } else if (r_st > 0.0) {
                    src = "stereo";
                } else if (r_bx > 0.0) {
                    src = "bbox";
                }
                double bx = 0.0, by = 0.0, bz = 0.0;
                if (camera_model_.valid() && camera_model_.fx > 0.0 && camera_model_.fy > 0.0) {
                    const double xn = (target.u_px - camera_model_.cx) / camera_model_.fx;
                    const double yn = (target.v_px - camera_model_.cy) / camera_model_.fy;
                    const double n = std::sqrt(xn * xn + yn * yn + 1.0);
                    const double dx = xn / n, dy = yn / n, dz = 1.0 / n;
                    const double* R = camera_model_.R_body_cam;
                    bx = R[0] * dx + R[1] * dy + R[2] * dz;
                    by = R[3] * dx + R[4] * dy + R[5] * dz;
                    bz = R[6] * dx + R[7] * dy + R[8] * dz;
                }
                std::printf("[VISION] cls=%d conf=%.2f uv=(%.1f,%.1f) wh=(%.1f,%.1f) r_st=%.2fm r_bx=%.2fm src=%s ray_body=(%+.2f,%+.2f,%+.2f)\n",
                            target.class_id, target.conf, target.u_px, target.v_px, target.w_px, target.h_px, r_st, r_bx, src, bx, by, bz);
            }
        }
    }
    const auto& result = runtime_.tick(signals);
    publishRoi(now_ns);
    return result;
}
}  // namespace pure_uav::app
