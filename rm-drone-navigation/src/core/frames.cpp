#include "rm_drone/core/frames.hpp"
namespace rm_drone {
Eigen::Vector3d enuVectorToNed(const Eigen::Vector3d& v) {
    return {v.y(), v.x(), -v.z()};
}
Eigen::Vector3d nedVectorToEnu(const Eigen::Vector3d& v) {
    return {v.y(), v.x(), -v.z()};
}
Eigen::Vector3d fluVectorToFrd(const Eigen::Vector3d& v) {
    return {v.x(), -v.y(), -v.z()};
}
Eigen::Vector3d frdVectorToFlu(const Eigen::Vector3d& v) {
    return {v.x(), -v.y(), -v.z()};
}
Eigen::Quaterniond bodyFrdToNedFromEulerDeg(double r, double p, double y) {
    constexpr double rad = 3.14159265358979323846 / 180.0;
    return Eigen::Quaterniond(Eigen::AngleAxisd(y * rad, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(p * rad, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(r * rad, Eigen::Vector3d::UnitX()));
}
}  // namespace rm_drone
