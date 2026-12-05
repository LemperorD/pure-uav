#include "rm_drone/sensor/depth_frame.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
namespace rm_drone {
bool CameraIntrinsics::valid() const {
    return width > 0 && height > 0 && std::isfinite(fx) && std::isfinite(fy) && fx > 0 && fy > 0 && std::isfinite(cx) && std::isfinite(cy) && cx >= 0 && cx < width && cy >= 0 && cy < height;
}
bool DepthRange::valid() const {
    return std::isfinite(near_m) && std::isfinite(far_m) && near_m > 0 && far_m > near_m;
}
bool DepthFrame::valid() const {
    if (width <= 0 || height <= 0 || !intrinsics.valid() || intrinsics.width != width || intrinsics.height != height || frame != Frame::CameraOptical || depth_m.size() != static_cast<size_t>(width) * static_cast<size_t>(height)) return false;
    for (float d : depth_m)
        if (!std::isnan(d) && (!std::isfinite(d) || d <= 0)) return false;
    return true;
}
bool DepthFrame::fresh(std::chrono::milliseconds max_age, Clock::time_point now) const {
    return max_age.count() >= 0 && receive_time != Clock::time_point{} && now >= receive_time && now - receive_time <= max_age;
}
CameraIntrinsics intrinsicsFromHfov(double hfov, int width, int height) {
    if (!std::isfinite(hfov) || hfov <= 0 || hfov >= std::acos(-1.0) || width <= 0 || height <= 0) throw std::invalid_argument("invalid FOV/image size");
    const double f = width / (2.0 * std::tan(hfov / 2.0));
    // Square pixels, zero skew/distortion, Gazebo default principal point at width/2,height/2.
    return {f, f, width / 2.0, height / 2.0, width, height};
}
float canonicalDepth(float d, const DepthRange& range) {
    if (!range.valid() || !std::isfinite(d) || d <= 0 || d < static_cast<float>(range.near_m) || d > static_cast<float>(range.far_m)) return std::numeric_limits<float>::quiet_NaN();
    return d;
}
Eigen::Matrix3d opticalToCameraLinkRotation() {
    Eigen::Matrix3d r;
    r << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    return r;
}
CameraExtrinsics oakDLiteOpticalToBodyFlu() {
    CameraExtrinsics e;
    e.rotation = opticalToCameraLinkRotation();
    e.translation_m = {.12 + .01233, .03 - .03, .242 - .24 + .01878};
    return e;
}
}  // namespace rm_drone
