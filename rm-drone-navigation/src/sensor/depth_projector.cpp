#include "rm_drone/sensor/depth_projector.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
namespace rm_drone {
DepthProjector::DepthProjector(DepthRange range, int stride) : range_(range), stride_(stride) {
    if (!range_.valid() || range_.far_m > std::numeric_limits<float>::max() || stride_ <= 0) throw std::invalid_argument("DepthProjector requires a finite positive range and stride");
}
DepthProjection DepthProjector::project(const DepthFrame& f) const {
    DepthProjection result;
    auto& cloud = result.cloud;
    cloud.frame = Frame::CameraOptical;
    cloud.source_sequence = f.sequence;
    cloud.timestamp = f.receive_time;
    cloud.simulation_time_ns = f.simulation_time_ns;
    // Validate structure only: individual bad depth values are skipped, never zero-filled.
    if (f.width <= 0 || f.height <= 0 || !f.intrinsics.valid() || f.intrinsics.width != f.width || f.intrinsics.height != f.height || f.frame != Frame::CameraOptical || f.depth_m.size() != static_cast<size_t>(f.width) * static_cast<size_t>(f.height)) {
        result.error = "invalid image shape, intrinsics or source frame";
        return result;
    }
    cloud.input_valid = true;
    auto valid = [&](float d) { return std::isfinite(d) && d > 0 && d >= static_cast<float>(range_.near_m) && d <= static_cast<float>(range_.far_m); };
    result.statistics.total_pixels = f.depth_m.size();
    for (float d : f.depth_m)
        if (valid(d)) ++result.statistics.valid_depth_pixels;
    // Use wide loop counters so a large legal stride cannot overflow int at the edge.
    for (int64_t v = 0; v < f.height; v += stride_)
        for (int64_t u = 0; u < f.width; u += stride_) {
            ++result.statistics.sampled_pixels;
            const float d = f.depth_m[static_cast<size_t>(v) * f.width + static_cast<size_t>(u)];
            if (!valid(d)) continue;
            PointXYZ point{(u - f.intrinsics.cx) * d / f.intrinsics.fx, (v - f.intrinsics.cy) * d / f.intrinsics.fy, d};
            if (!std::isfinite(point.x) || !std::isfinite(point.y)) continue;
            cloud.points.push_back(point);
        }
    result.statistics.generated_points = cloud.points.size();
    result.statistics.projection_ratio = result.statistics.valid_depth_pixels ? static_cast<double>(cloud.points.size()) / result.statistics.valid_depth_pixels : 0;
    return result;
}
}  // namespace rm_drone
