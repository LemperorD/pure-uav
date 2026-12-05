#pragma once
#include <string>

#include "rm_drone/sensor/depth_frame.hpp"
namespace rm_drone {
struct ProjectionStatistics {
    size_t total_pixels{0}, valid_depth_pixels{0}, sampled_pixels{0}, generated_points{0};
    // generated_points / all valid depth pixels; zero when no valid pixels exist.
    double projection_ratio{0};
};
struct DepthProjection {
    PointCloud cloud;
    ProjectionStatistics statistics;
    std::string error;  // Nonempty only for invalid input structure/calibration/frame.
};
class DepthProjector {
  public:
    explicit DepthProjector(DepthRange range, int pixel_stride = 1);
    DepthProjection project(const DepthFrame& frame) const;
    int stride() const {
        return stride_;
    }

  private:
    DepthRange range_;
    int stride_;
};
}  // namespace rm_drone
