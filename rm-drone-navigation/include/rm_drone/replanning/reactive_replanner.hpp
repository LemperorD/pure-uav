#pragma once
#include <functional>

#include "rm_drone/planning/grid_astar.hpp"
namespace rm_drone::replanning {
using planning::WorldPoint;
enum class State { Idle, ValidPath, ReplanRequired, Planning, Blocked, GoalReached, CurrentPoseUnsafe, GoalInvalid, MapChanged, SearchBudgetExceeded, PlanningFailed };
enum class Reason { None, GoalSet, Cancelled, InitialPlan, UnchangedRevision, RevisionSafe, PathInvalidated, RetryAfterRevision, CurrentUnsafe, GoalUnsafe, GoalOutside, InvalidPose, ExpectedRevisionMismatch, OperationRevisionChanged, BudgetFailure, PlannerFailure, ReachedGoal };
enum class FailureStage { CurrentPose, Goal, Connector, Waypoint, Edge };
const char* toString(State);
const char* toString(Reason);
const char* toString(FailureStage);
struct ManagerConfig {
    double goal_tolerance_m{1e-6};
    bool valid() const;
};
struct ActivePlan {
    std::vector<Eigen::Vector3d> path;  // World coordinates, never local indices.
    WorldPoint goal;
    uint64_t planned_revision{0}, validated_revision{0};
    std::size_t progress_index{0};  // Selected NEXT waypoint; monotonic per path.
};
struct Failure {
    FailureStage stage{FailureStage::CurrentPose};
    std::size_t path_index{0};
    WorldPoint from, to;
    collision::CollisionResult collision;
};
struct Totals {
    uint64_t updates{0}, validations{0}, replans{0}, revision_changes{0};
};
struct UpdateResult {
    State state{State::Idle};
    Reason reason{Reason::None}, replan_reason{Reason::None};
    uint64_t revision_start{0}, revision_end{0};
    bool validation_performed{false}, replanned{false};
    std::optional<ActivePlan> active;             // Present ONLY in ValidPath.
    std::vector<Eigen::Vector3d> remaining_path;  // current -> next -> ... -> goal
    std::optional<Failure> failure;
    std::optional<planning::PlanResult> planner_result;
    std::vector<State> transitions;  // Includes transient ReplanRequired/Planning.
    std::size_t sphere_queries{0}, sweep_queries{0}, remaining_edges_checked{0};
    double validation_ms{0}, replan_ms{0}, update_ms{0};
    double operation_start_s{0};
    std::optional<double> validation_detect_s, replan_start_s, replan_finish_s;
    Totals totals;
};
// Test-only sequential epoch mutation; never permits concurrent map writes.
struct UpdateHooks {
    std::function<void()> before_commit;
};
// Controller-free, non-owning synchronous manager. Caller serializes every map
// write with the ENTIRE update (and active-path reads). No internal map lock.
class ReactiveReplanner {
  public:
    ReactiveReplanner(const mapping::OccupancyMap&, collision::CollisionConfig = {}, planning::PlannerConfig = {}, ManagerConfig = {});
    void setGoal(WorldPoint);
    void cancelGoal();
    UpdateResult update(WorldPoint current, std::optional<uint64_t> expected_revision = {}, UpdateHooks hooks = {});
    State state() const {
        return state_;
    }
    const std::optional<ActivePlan>& active() const {
        return active_;
    }
    const std::optional<WorldPoint>& goal() const {
        return goal_;
    }
    Totals totals() const {
        return totals_;
    }

  private:
    collision::CollisionChecker checker_;
    planning::GridAStar planner_;
    ManagerConfig config_;
    State state_{State::Idle};
    std::optional<WorldPoint> goal_;
    std::optional<ActivePlan> active_;
    std::optional<uint64_t> last_attempt_revision_, last_observed_revision_;
    Totals totals_;
};
}  // namespace rm_drone::replanning
