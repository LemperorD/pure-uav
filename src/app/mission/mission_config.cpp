#include "mission/mission_config.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace pure_uav::app::mission {
bool loadRuntimeConfig(const std::string& path, RuntimeConfig& out, std::string& error) {
    try {
        RuntimeConfig config;
        const auto root = YAML::LoadFile(path);
        if (!root.IsMap() || root.size() != 1 || !root["mission"].IsMap()) {
            throw std::invalid_argument("expected a single mission mapping");
        }
        auto& m = config.mission;
        const std::pair<const char*, double*> doubles[] = {{"takeoff_height_m", &m.takeoff_height_m},
                                                           {"position_tolerance_m", &m.position_tolerance_m},
                                                           {"settled_speed_mps", &m.settled_speed_mps},
                                                           {"settle_time_s", &m.settle_time_s},
                                                           {"pose_max_age_s", &m.pose_max_age_s},
                                                           {"target_max_age_s", &m.target_max_age_s},
                                                           {"target_lost_timeout_s", &m.target_lost_timeout_s},
                                                           {"target_confirm_window_s", &m.target_confirm_window_s},
                                                           {"min_target_confidence", &m.min_target_confidence},
                                                           {"preflight_timeout_s", &m.preflight_timeout_s},
                                                           {"setup_timeout_s", &m.setup_timeout_s},
                                                           {"takeoff_timeout_s", &m.takeoff_timeout_s},
                                                           {"search_timeout_s", &m.search_timeout_s},
                                                           {"target_max_range_m", &m.target_max_range_m},
                                                           {"search_yaw_rate_rps", &m.search_yaw_rate_rps},
                                                           {"search_yaw_gain_rps_per_px", &m.search_yaw_gain_rps_per_px},
                                                           {"search_yaw_deadband_px", &m.search_yaw_deadband_px},
                                                           {"search_yaw_center_u_px", &m.search_yaw_center_u_px},
                                                           {"search_yaw_sweep_rad", &m.search_yaw_sweep_rad},
                                                           {"search_yaw_candidate_hold_s", &m.search_yaw_candidate_hold_s},
                                                           {"search_yaw_candidate_rate_rps", &m.search_yaw_candidate_rate_rps},
                                                           {"camera_height_above_body_m", &m.camera_height_above_body_m},
                                                           {"camera_forward_offset_m", &m.camera_forward_offset_m},
                                                           {"camera_lateral_offset_m", &m.camera_lateral_offset_m},
                                                           {"roi_size_px", &m.roi_size_px},
                                                           {"roi_max_range_m", &m.roi_max_range_m},
                                                           {"strike_align_u_offset_px", &m.strike_align_u_offset_px},
                                                           {"strike_vertical_gain_m_per_px", &m.strike_vertical_gain_m_per_px},
                                                           {"strike_altitude_trim_limit_m", &m.strike_altitude_trim_limit_m},
    {"strike_lateral_gain_m_per_px", &m.strike_lateral_gain_m_per_px},
    {"strike_lateral_trim_limit_m", &m.strike_lateral_trim_limit_m},
    {"strike_lateral_bias_m", &m.strike_lateral_bias_m},
                                                           {"visual_engage_range_m", &m.visual_engage_range_m},
                                                           {"visual_front_offset_m", &m.visual_front_offset_m},
                                                           {"visual_contact_height_bias_m", &m.visual_contact_height_bias_m},
                                                           {"visual_press_depth_m", &m.visual_press_depth_m},
                                                           {"visual_plate_width_m", &m.visual_plate_width_m},
                                                           {"visual_approach_speed_mps", &m.visual_approach_speed_mps},
                                                           {"visual_strike_speed_mps", &m.visual_strike_speed_mps},
                                                           {"visual_recheck_backoff_m", &m.visual_recheck_backoff_m},
                                                           {"visual_recheck_timeout_s", &m.visual_recheck_timeout_s},
                                                           {"visual_recheck_arrive_timeout_s", &m.visual_recheck_arrive_timeout_s},
                                                           {"visual_detach_hold_s", &m.visual_detach_hold_s},
                                                           {"visual_detach_climb_mps", &m.visual_detach_climb_mps},
                                                           {"strike_timeout_s", &m.strike_timeout_s},
                                                           {"return_timeout_s", &m.return_timeout_s},
                                                           {"landing_timeout_s", &m.landing_timeout_s},
                                                           {"mission_timeout_s", &m.mission_timeout_s},
                                                           {"request_retry_s", &m.request_retry_s},
                                                           {"prestream_s", &config.prestream_s},
                                                           {"strike_speed_mps", &m.strike_speed_mps},
                                                           {"strike_press_boost", &m.strike_press_boost},
                                                           {"strike_normal_north_m", &m.strike_normal_north_m},
                                                           {"strike_normal_east_m", &m.strike_normal_east_m},
                                                           {"strike_normal_down_m", &m.strike_normal_down_m},
                                                           {"strike_standoff_m", &m.strike_standoff_m},
                                                           {"strike_range_standoff_m", &m.strike_range_standoff_m},
                                                           {"strike_range_center_m", &m.strike_range_center_m},
                                                           {"strike_range_descent_m", &m.strike_range_descent_m},
                                                           {"strike_range_contact_m", &m.strike_range_contact_m},
                                                           {"strike_range_ground_m", &m.strike_range_ground_m},
                                                           {"press_duration_s", &m.press_duration_s},
                                                           {"press_depth_m", &m.press_depth_m},
                                                           {"press_forward_speed_mps", &m.press_forward_speed_mps},
                                                           {"press_altitude_offset_m", &m.press_altitude_offset_m},
                                                           {"press_contact_loss_timeout_s", &m.press_contact_loss_timeout_s},
                                                           {"press_wall_timeout_s", &m.press_wall_timeout_s},
                                                           {"press_recover_backoff_m", &m.press_recover_backoff_m},
                                                           {"press_recover_timeout_s", &m.press_recover_timeout_s},
                                                           {"press_reapply_timeout_s", &m.press_reapply_timeout_s},
                                                           {"press_exit_backoff_m", &m.press_exit_backoff_m},
                                                           {"recoil_stuck_timeout_s", &m.recoil_stuck_timeout_s},
                                                           {"recoil_stuck_radius_m", &m.recoil_stuck_radius_m},
                                                           {"press_exit_climb_m", &m.press_exit_climb_m},
                                                           {"press_exit_timeout_s", &m.press_exit_timeout_s},
                                                           {"press_exit_climb_hold_s", &m.press_exit_climb_hold_s},
                                                           {"press_exit_climb_speed_mps", &m.press_exit_climb_speed_mps},
                                                           {"approach_standoff_m", &m.approach_standoff_m},
                                                           {"approach_hover_s", &m.approach_hover_s},
                                                           {"approach_speed_mps", &m.approach_speed_mps},
                                                           {"approach_backoff_speed_mps", &m.approach_backoff_speed_mps},
                                                           {"approach_tolerance_m", &m.approach_tolerance_m},
                                                           {"approach_max_travel_m", &m.approach_max_travel_m},
                                                           {"approach_min_height_m", &m.approach_min_height_m},
                                                           {"approach_max_height_m", &m.approach_max_height_m},
                                                           {"max_setpoint_gap_s", &config.max_setpoint_gap_s}};
        for (const auto& entry : root["mission"]) {
            const auto key = entry.first.as<std::string>();
            bool known = false;
            for (const auto& field : doubles) {
                if (key == field.first) {
                    *field.second = entry.second.as<double>();
                    known = true;
                    break;
                }
            }
            if (key == "target_class") {
                m.target_class = entry.second.as<int>();
                known = true;
            }
            if (key == "target_mode") {
                const auto mode = entry.second.as<std::string>();
                if (mode == "visual") {
                    m.target_mode = TargetMode::kVisual;
                } else if (mode == "known_pose") {
                    m.target_mode = TargetMode::kKnownPose;
                } else {
                    throw std::invalid_argument("target_mode must be visual or known_pose");
                }
                known = true;
            }
            if (key == "engage_mode") {
                const auto mode = entry.second.as<std::string>();
                if (mode == "standoff") {
                    m.engage_mode = EngageMode::kStandoff;
                } else if (mode == "low_visual") {
                    m.engage_mode = EngageMode::kLowVisual;
                } else if (mode == "safe_approach") {
                    m.engage_mode = EngageMode::kSafeApproach;
                } else {
                    throw std::invalid_argument("engage_mode must be standoff, low_visual or safe_approach");
                }
                known = true;
            }
            if (key == "visual_recheck_confirm_frames") {
                const int frames = entry.second.as<int>();
                if (frames < 1 || frames > 20) {
                    throw std::invalid_argument("visual_recheck_confirm_frames must be in 1..20");
                }
                m.visual_recheck_confirm_frames = static_cast<unsigned>(frames);
                known = true;
            }
            if (key == "search_north_m") {
                m.search_north_m = entry.second.as<double>();
                known = true;
            }
            if (key == "search_east_m") {
                m.search_east_m = entry.second.as<double>();
                known = true;
            }
            if (key == "search_altitude_m") {
                m.search_altitude_m = entry.second.as<double>();
                known = true;
            }
            if (key == "strike_north_m") {
                m.strike_north_m = entry.second.as<double>();
                known = true;
            }
            if (key == "strike_east_m") {
                m.strike_east_m = entry.second.as<double>();
                known = true;
            }
            if (key == "strike_altitude_m") {
                m.strike_altitude_m = entry.second.as<double>();
                known = true;
            }
            if (key == "impact_hold_s") {
                m.impact_hold_s = entry.second.as<double>();
                known = true;
            }
            if (key == "retreat_distance_m") {
                m.retreat_distance_m = entry.second.as<double>();
                known = true;
            }
            if (key == "retreat_speed_mps") {
                m.retreat_speed_mps = entry.second.as<double>();
                known = true;
            }
            if (key == "multi_hit_count") {
                const int count = entry.second.as<int>();
                // 0 = 不限次数，完全由 multi_hit_window_s 的时间窗收尾。
                if (count < 0 || count > 200) {
                    throw std::invalid_argument("multi_hit_count must be in 0..200");
                }
                m.multi_hit_count = count;
                known = true;
            }
            if (key == "rehit_backoff_m") {
                m.rehit_backoff_m = entry.second.as<double>();
                known = true;
            }
            if (key == "rehit_backoff_speed_mps") {
                m.rehit_backoff_speed_mps = entry.second.as<double>();
                known = true;
            }
            if (key == "rehit_settle_s") {
                m.rehit_settle_s = entry.second.as<double>();
                known = true;
            }
            if (key == "rehit_backoff_timeout_s") {
                m.rehit_backoff_timeout_s = entry.second.as<double>();
                known = true;
            }
            if (key == "rehit_confirm_guard_s") {
                m.rehit_confirm_guard_s = entry.second.as<double>();
                known = true;
            }
            if (key == "multi_hit_window_s" || key == "multi_hit_timeout_s") {
                // multi_hit_timeout_s 是旧名，保留解析避免历史配置报未知键。
                m.multi_hit_window_s = entry.second.as<double>();
                known = true;
            }
            if (key == "cruise_timeout_s") {
                m.cruise_timeout_s = entry.second.as<double>();
                known = true;
            }
            if (key == "target_confirm_frames") {
                const int frames = entry.second.as<int>();
                if (frames < 1 || frames > 100) {
                    throw std::invalid_argument("target_confirm_frames must be in 1..100");
                }
                m.target_confirm_frames = static_cast<unsigned>(frames);
                known = true;
            }
            if (key == "press_max_recover_count") {
                const int count = entry.second.as<int>();
                if (count < 0 || count > 100) {
                    throw std::invalid_argument("press_max_recover_count must be in 0..100");
                }
                m.press_max_recover_count = count;
                known = true;
            }
            if (key == "press_max_episodes") {
                const int count = entry.second.as<int>();
                if (count < 0 || count > 100) {
                    throw std::invalid_argument("press_max_episodes must be in 0..100");
                }
                m.press_max_episodes = count;
                known = true;
            }
            if (key == "navigation_px4_fallback") {
                m.navigation_px4_fallback = entry.second.as<bool>();
                known = true;
            }
            if (key == "allow_bbox_range") {
                m.allow_bbox_range = entry.second.as<bool>();
                known = true;
            }
            if (key == "approach_track_altitude") {
                m.approach_track_altitude = entry.second.as<bool>();
                known = true;
            }
            if (!known) {
                throw std::invalid_argument("unknown mission setting: " + key);
            }
        }
        const MissionController validate(m);
        (void)validate;
        if (m.pose_max_age_s > std::numeric_limits<int>::max() / 1000.0 || m.target_max_age_s > 1e9 || !std::isfinite(config.prestream_s) || !std::isfinite(config.max_setpoint_gap_s) || config.max_setpoint_gap_s <= 0 || config.prestream_s <= config.max_setpoint_gap_s ||
            config.prestream_s >= m.setup_timeout_s) {
            throw std::invalid_argument("invalid mission prestream_s or max_setpoint_gap_s");
        }
        out = config;
        error.clear();
        return true;
    } catch (const std::exception& exception) {
        error = path + ": " + exception.what();
        return false;
    }
}
}  // namespace pure_uav::app::mission
