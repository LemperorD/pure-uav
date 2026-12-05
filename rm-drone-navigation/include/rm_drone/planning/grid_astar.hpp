#pragma once
#include "rm_drone/planning/planner_types.hpp"
namespace rm_drone::planning {
// Non-owning, synchronous. Caller freezes map writes for the entire plan call.
// Geometry-only map metadata; all safety decisions go through CollisionChecker.
class GridAStar {
  public:
    GridAStar(const mapping::OccupancyMap&, collision::CollisionConfig = {}, PlannerConfig = {});
    PlanResult plan(const PlanRequest&, bool record_trace = false) const;

  private:
    const mapping::OccupancyMap& map_;
    collision::CollisionChecker collision_;
    PlannerConfig config_;
};
}  // namespace rm_drone::planning
