#include "rm_drone/core/types.hpp"

#include <cmath>
namespace rm_drone {
bool StampedPose::finite() const {
    return pose.position_m.allFinite() && pose.orientation.coeffs().allFinite() && std::abs(pose.orientation.norm() - 1.0) <= 1e-9 && receive_time != Clock::time_point{} && (!simulation_time_ns || *simulation_time_ns >= 0);
}
bool DroneState::finite() const {
    return pose.position_m.allFinite() && velocity.linear_m_s.allFinite() && pose.orientation.coeffs().allFinite() && std::isfinite(roll_deg) && std::isfinite(pitch_deg) && std::isfinite(yaw_deg);
}
bool DroneState::fresh(std::chrono::milliseconds age) const {
    const auto now = freshness_now.value_or(Clock::now());
    auto recent = [&](Clock::time_point t) { return t != Clock::time_point{} && t <= now && now - t <= age; };
    return connected && finite() && position_valid && attitude_valid && armed_valid && in_air_valid && mode_valid && health_valid && recent(position_time) && recent(attitude_time) && recent(armed_time) && recent(in_air_time) && recent(mode_time) && recent(health_time);
}
bool validCommand(const VelocityNedCommand& v, double h, double z) {
    return std::isfinite(v.north_m_s) && std::isfinite(v.east_m_s) && std::isfinite(v.down_m_s) && std::isfinite(v.yaw_deg) && std::hypot(v.north_m_s, v.east_m_s) <= h && std::abs(v.down_m_s) <= z && v.yaw_deg >= -180.0 && v.yaw_deg <= 180.0;
}
const char* toString(FlightMode m) {
    switch (m) {
        case FlightMode::Unknown:
            return "Unknown";
        case FlightMode::Ready:
            return "Ready";
        case FlightMode::Takeoff:
            return "Takeoff";
        case FlightMode::Hold:
            return "Hold";
        case FlightMode::Mission:
            return "Mission";
        case FlightMode::ReturnToLaunch:
            return "RTL";
        case FlightMode::Land:
            return "Land";
        case FlightMode::Offboard:
            return "Offboard";
        case FlightMode::Other:
            return "Other";
    }
    return "Unknown";
}
}  // namespace rm_drone
