#include "rm_drone/core/pointcloud_transform.hpp"

#include <cmath>
#include <stdexcept>
namespace rm_drone {
bool RigidFrameTransform::valid(double tolerance) const {
    const auto knownFrame = [](Frame frame) {
        switch (frame) {
            case Frame::GazeboWorldEnu:
            case Frame::LocalNed:
            case Frame::BodyFrd:
            case Frame::BodyFlu:
            case Frame::CameraOptical:
                return true;
        }
        return false;
    };
    if (!knownFrame(source_frame) || !knownFrame(target_frame)) return false;
    if (!std::isfinite(tolerance) || tolerance <= 0 || !T_target_source.matrix().allFinite()) return false;
    const Eigen::Matrix3d r = T_target_source.linear();
    return (r.transpose() * r).isApprox(Eigen::Matrix3d::Identity(), tolerance) && std::abs(r.determinant() - 1.0) <= tolerance && T_target_source.matrix().row(3).isApprox(Eigen::RowVector4d{0, 0, 0, 1}, tolerance);
}
PointCloud transformPointCloud(const PointCloud& input, const RigidFrameTransform& transform) {
    if (!input.input_valid || input.frame != transform.source_frame || !transform.valid()) throw std::invalid_argument("pointcloud input/frame or rigid transform invalid");
    PointCloud output;
    output.frame = transform.target_frame;
    output.timestamp = input.timestamp;
    output.simulation_time_ns = input.simulation_time_ns;
    output.source_sequence = input.source_sequence;
    output.input_valid = input.input_valid;
    for (const auto& p : input.points) {
        Eigen::Vector3d point{p.x, p.y, p.z};
        if (!point.allFinite()) throw std::invalid_argument("pointcloud contains nonfinite point");
        const Eigen::Vector3d target = transform.T_target_source * point;
        if (!target.allFinite()) throw std::invalid_argument("nonfinite transformed point");
        output.points.push_back({target.x(), target.y(), target.z()});
    }
    return output;
}
}  // namespace rm_drone
