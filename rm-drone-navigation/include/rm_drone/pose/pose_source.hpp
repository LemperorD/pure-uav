#pragma once
#include <optional>

#include "rm_drone/pose/pose_estimate.hpp"
namespace rm_drone {
class PoseSource {
  public:
    virtual ~PoseSource() = default;
    // Phase5B navigation API; invalid default keeps legacy GT adapters fail
    // closed.
    virtual PoseEstimate latest() const {
        return {};
    }
    virtual PoseEstimate atSimulationTime(int64_t, int64_t = 60000000) const {
        return {};
    }
    virtual bool start() {
        return true;
    }
    virtual void stop() {
    }
    virtual std::optional<StampedPose> latestPose() const {
        return {};
    }
    virtual std::optional<StampedPose> nearestSimulationPose(int64_t, int64_t) const {
        return {};
    }
};
}  // namespace rm_drone
