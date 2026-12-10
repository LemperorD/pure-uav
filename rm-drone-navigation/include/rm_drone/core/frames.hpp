#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
namespace rm_drone {
// Only basis conversion. Origin translation must be supplied by the caller for positions.
Eigen::Vector3d enuVectorToNed(const Eigen::Vector3d& enu);
Eigen::Vector3d nedVectorToEnu(const Eigen::Vector3d& ned);
Eigen::Vector3d fluVectorToFrd(const Eigen::Vector3d& flu);
Eigen::Vector3d frdVectorToFlu(const Eigen::Vector3d& frd);
Eigen::Quaterniond bodyFrdToNedFromEulerDeg(double roll_deg, double pitch_deg, double yaw_deg);
}  // namespace rm_drone
