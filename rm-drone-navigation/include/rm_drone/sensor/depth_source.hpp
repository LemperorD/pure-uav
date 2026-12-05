#pragma once
#include "rm_drone/sensor/depth_frame.hpp"
namespace rm_drone {
class DepthSource {
  public:
    virtual ~DepthSource() = default;
    virtual bool start() = 0;
    virtual void stop() = 0;
    // Empty before first calibrated image, after stop, and after configured stale timeout.
    virtual std::optional<DepthFrame> latestFrame() const = 0;
};
}  // namespace rm_drone
