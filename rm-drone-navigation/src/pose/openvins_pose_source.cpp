#include "rm_drone/pose/openvins_pose_source.hpp"
#include <cmath>
#include <stdexcept>
namespace rm_drone {
namespace {
bool proper(const Eigen::Matrix3d &r) {
  return r.allFinite() &&
         (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
         std::abs(r.determinant() - 1) < 1e-6;
}
bool finite(const OpenVinsState &s) {
  return s.initialized && s.timestamp_ns >= 0 &&
         proper(s.rotation_global_to_imu) &&
         s.position_imu_global.allFinite() &&
         s.velocity_imu_global.allFinite() &&
         s.angular_velocity_imu.allFinite();
}
} // namespace
OpenVinsPoseSource::OpenVinsPoseSource(Eigen::Isometry3d transform,
                                       std::chrono::milliseconds freshness,
                                       std::function<int64_t()> simulation_now)
    : imu_from_body_(std::move(transform)), freshness_(freshness),
      simulation_now_(std::move(simulation_now)) {
  if (!proper(imu_from_body_.linear()) ||
      !imu_from_body_.matrix().allFinite() || freshness.count() <= 0)
    throw std::invalid_argument("invalid IMU/body transform or freshness");
}
bool OpenVinsPoseSource::alignOnce(const OpenVinsState &s,
                                   const Eigen::Vector3d &start, double yaw) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (aligned_ || failed_ || !finite(s) || !start.allFinite() ||
      !std::isfinite(yaw))
    return false;
  Eigen::Matrix3d global_body =
      s.rotation_global_to_imu.transpose() * imu_from_body_.linear();
  double current_yaw = std::atan2(global_body(1, 0), global_body(0, 0));
  world_from_global_.linear() =
      Eigen::AngleAxisd(yaw - current_yaw, Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  Eigen::Vector3d body_global =
      s.position_imu_global +
      s.rotation_global_to_imu.transpose() * imu_from_body_.translation();
  world_from_global_.translation() =
      start - world_from_global_.linear() * body_global;
  aligned_ = true;
  return true;
}
PoseEstimate OpenVinsPoseSource::convert(const OpenVinsState &s) const {
  PoseEstimate p;
  if (!finite(s))
    return p;
  auto global_imu = s.rotation_global_to_imu.transpose().eval();
  p.simulation_time_ns = s.timestamp_ns;
  p.timestamp = s.timestamp_ns / 1e9;
  p.receive_time = s.receive_time;
  p.position_world =
      world_from_global_ *
      (s.position_imu_global + global_imu * imu_from_body_.translation());
  p.orientation_world = Eigen::Quaterniond(world_from_global_.linear() *
                                           global_imu * imu_from_body_.linear())
                            .normalized();
  p.velocity_world =
      world_from_global_.linear() *
      (s.velocity_imu_global +
       global_imu * s.angular_velocity_imu.cross(imu_from_body_.translation()));
  p.position_before_ns = p.position_after_ns = p.attitude_before_ns =
      p.attitude_after_ns = s.timestamp_ns;
  p.valid = true;
  return p;
}
bool OpenVinsPoseSource::push(const OpenVinsState &s) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!aligned_ || failed_)
    return false;
  if (!finite(s) || (!history_.empty() &&
                     s.timestamp_ns <= history_.back().simulation_time_ns)) {
    failed_ = true;
    history_.clear();
    return false; // Never reanchor across reset/nonfinite state.
  }
  history_.push_back(convert(s));
  while (history_.size() > 600)
    history_.pop_front();
  return true;
}
bool OpenVinsPoseSource::fresh() const {
  if (history_.empty()) return false;
  if (simulation_now_) {
    auto now = simulation_now_();
    auto age = now - history_.back().simulation_time_ns;
    return now >= 0 && age <= std::chrono::duration_cast<std::chrono::nanoseconds>(freshness_).count();
  }
  return Clock::now() - history_.back().receive_time <= freshness_;
}
PoseEstimate OpenVinsPoseSource::latest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (failed_ || history_.empty() ||
      !fresh())
    return {};
  return history_.back();
}
PoseEstimate OpenVinsPoseSource::atSimulationTime(int64_t t,
                                                  int64_t gap) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (failed_ || history_.empty() || t < 0 || gap <= 0 ||
      !fresh())
    return {};
  for (size_t i = 0; i < history_.size(); ++i) {
    const auto &b = history_[i];
    if (b.simulation_time_ns == t)
      return b;
    if (b.simulation_time_ns > t) {
      if (i == 0)
        return {};
      const auto &a = history_[i - 1];
      auto span = b.simulation_time_ns - a.simulation_time_ns;
      if (span > gap)
        return {};
      double u = double(t - a.simulation_time_ns) / span;
      PoseEstimate r = b;
      r.timestamp = t / 1e9;
      r.simulation_time_ns = t;
      r.position_world = (1 - u) * a.position_world + u * b.position_world;
      r.velocity_world = (1 - u) * a.velocity_world + u * b.velocity_world;
      r.orientation_world =
          a.orientation_world.slerp(u, b.orientation_world).normalized();
      r.position_before_ns = r.attitude_before_ns = a.simulation_time_ns;
      r.position_after_ns = r.attitude_after_ns = b.simulation_time_ns;
      return r;
    }
  }
  return {};
}
Eigen::Isometry3d OpenVinsPoseSource::alignment() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return world_from_global_;
}
bool OpenVinsPoseSource::aligned() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return aligned_ && !failed_;
}
} // namespace rm_drone
