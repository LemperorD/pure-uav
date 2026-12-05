#pragma once
#include <memory>

#include "rm_drone/pose/gazebo_pose_source.hpp"
#include "rm_drone/pose/pose_source.hpp"
namespace rm_drone {
// Evaluator/test-only adapter. Navigation targets do not link this
// implementation.
class GtPoseSource final : public PoseSource {
  public:
    GtPoseSource();
    explicit GtPoseSource(GazeboPoseConfig config);
    ~GtPoseSource() override;
    bool start() override;
    void stop() override;
    PoseEstimate latest() const override;
    PoseEstimate atSimulationTime(int64_t, int64_t = 60000000) const override;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}  // namespace rm_drone
