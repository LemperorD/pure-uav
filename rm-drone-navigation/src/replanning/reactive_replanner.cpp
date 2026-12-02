#include "rm_drone/replanning/reactive_replanner.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace rm_drone::replanning {
namespace {
double secondsNow() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}
double elapsedMs(Clock::time_point begin) {
  return std::chrono::duration<double, std::milli>(Clock::now() - begin)
      .count();
}
std::size_t nextWaypoint(const ActivePlan &a, const Eigen::Vector3d &p) {
  if (a.path.size() < 2)
    return 0;
  const std::size_t first = a.progress_index > 0 ? a.progress_index - 1 : 0;
  std::size_t selected = std::max<std::size_t>(1, a.progress_index);
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t j = first; j + 1 < a.path.size(); ++j) {
    const Eigen::Vector3d d = a.path[j + 1] - a.path[j];
    const double den = d.squaredNorm();
    const double t =
        den > 0 ? std::clamp((p - a.path[j]).dot(d) / den, 0., 1.) : 0;
    const double distance = (p - (a.path[j] + t * d)).squaredNorm();
    // Strict distance tie retains the EARLIEST forward segment.
    if (distance < best) {
      best = distance;
      selected = j + 1;
    }
  }
  return std::max(a.progress_index, selected);
}
std::vector<Eigen::Vector3d> remaining(const ActivePlan &a, WorldPoint p) {
  std::vector<Eigen::Vector3d> v{p.position_m};
  for (std::size_t k = a.progress_index; k < a.path.size(); ++k)
    if (v.back() != a.path[k])
      v.push_back(a.path[k]);
  if (v.back() != a.goal.position_m)
    v.push_back(a.goal.position_m);
  return v;
}
} // namespace
bool ManagerConfig::valid() const {
  return std::isfinite(goal_tolerance_m) && goal_tolerance_m >= 0;
}
const char *toString(State s) {
#define CASE(n)                                                                \
  case State::n:                                                               \
    return #n
  switch (s) {
    CASE(Idle);
    CASE(ValidPath);
    CASE(ReplanRequired);
    CASE(Planning);
    CASE(Blocked);
    CASE(GoalReached);
    CASE(CurrentPoseUnsafe);
    CASE(GoalInvalid);
    CASE(MapChanged);
    CASE(SearchBudgetExceeded);
    CASE(PlanningFailed);
  }
#undef CASE
  return "PlanningFailed";
}
const char *toString(Reason s) {
#define CASE(n)                                                                \
  case Reason::n:                                                              \
    return #n
  switch (s) {
    CASE(None);
    CASE(GoalSet);
    CASE(Cancelled);
    CASE(InitialPlan);
    CASE(UnchangedRevision);
    CASE(RevisionSafe);
    CASE(PathInvalidated);
    CASE(RetryAfterRevision);
    CASE(CurrentUnsafe);
    CASE(GoalUnsafe);
    CASE(GoalOutside);
    CASE(InvalidPose);
    CASE(ExpectedRevisionMismatch);
    CASE(OperationRevisionChanged);
    CASE(BudgetFailure);
    CASE(PlannerFailure);
    CASE(ReachedGoal);
  }
#undef CASE
  return "PlannerFailure";
}
const char *toString(FailureStage s) {
#define CASE(n)                                                                \
  case FailureStage::n:                                                        \
    return #n
  switch (s) {
    CASE(CurrentPose);
    CASE(Goal);
    CASE(Connector);
    CASE(Waypoint);
    CASE(Edge);
  }
#undef CASE
  return "CurrentPose";
}
ReactiveReplanner::ReactiveReplanner(const mapping::OccupancyMap &map,
                                     collision::CollisionConfig cc,
                                     planning::PlannerConfig pc,
                                     ManagerConfig mc)
    : checker_(map, cc), planner_(map, cc, pc), config_(mc) {
  if (!mc.valid())
    throw std::invalid_argument("invalid manager config");
}
void ReactiveReplanner::setGoal(WorldPoint goal) {
  goal_ = goal;
  active_.reset();
  last_attempt_revision_.reset();
  state_ = State::ReplanRequired;
}
void ReactiveReplanner::cancelGoal() {
  goal_.reset();
  active_.reset();
  last_attempt_revision_.reset();
  state_ = State::Idle;
}
UpdateResult ReactiveReplanner::update(WorldPoint current,
                                       std::optional<uint64_t> expected,
                                       UpdateHooks hooks) {
  const auto begin = Clock::now();
  UpdateResult out;
  out.operation_start_s = secondsNow();
  out.revision_start = checker_.revision();
  ++totals_.updates;
  if (last_observed_revision_ && *last_observed_revision_ != out.revision_start)
    ++totals_.revision_changes;
  last_observed_revision_ = out.revision_start;
  auto candidate = active_;
  out.transitions.push_back(state_);
  auto transition = [&](State s) {
    if (out.transitions.back() != s)
      out.transitions.push_back(s);
    out.state = s;
  };
  auto finish = [&](State s, Reason reason) {
    // Candidate is never committed until the final epoch check.
    if (hooks.before_commit)
      hooks.before_commit();
    out.revision_end = checker_.revision();
    if (out.revision_end != out.revision_start) {
      s = State::MapChanged;
      reason = Reason::OperationRevisionChanged;
      candidate.reset();
      // Successful planner diagnostics from a discarded epoch cannot advertise
      // a path.
      if (out.planner_result) {
        out.planner_result->status = planning::PlanStatus::MapChanged;
        out.planner_result->path.clear();
        out.planner_result->path_cost = 0;
        out.planner_result->path_length_m = 0;
        out.planner_result->final_validation_passed = false;
        out.planner_result->revision_end = out.revision_end;
      }
    }
    transition(s);
    out.reason = reason;
    state_ = s;
    active_ = s == State::ValidPath ? candidate : std::nullopt;
    out.active = active_;
    if (active_)
      out.remaining_path = remaining(*active_, current);
    out.totals = totals_;
    out.update_ms = elapsedMs(begin);
    return out;
  };
  auto fail = [&](FailureStage stage, std::size_t i, WorldPoint a, WorldPoint b,
                  collision::CollisionResult c) {
    if (!out.failure) {
      out.failure = Failure{stage, i, a, b, c};
      out.validation_detect_s = secondsNow();
    }
  };
  auto sphere = [&](WorldPoint p) {
    ++out.sphere_queries;
    return checker_.checkVehicleSphere(p);
  };
  auto sweep = [&](WorldPoint a, WorldPoint b) {
    ++out.sweep_queries;
    return checker_.checkVehicleSweep(a, b);
  };
  if (expected && *expected != out.revision_start)
    return finish(State::MapChanged, Reason::ExpectedRevisionMismatch);
  if (!goal_)
    return finish(State::Idle, Reason::None);
  const auto now_safe = sphere(current);
  if (!current.valid() || !now_safe.safe) {
    fail(FailureStage::CurrentPose, 0, current, current, now_safe);
    return finish(State::CurrentPoseUnsafe, current.valid()
                                                ? Reason::CurrentUnsafe
                                                : Reason::InvalidPose);
  }
  const auto goal_safe = sphere(*goal_);
  if (!goal_->valid() || !goal_safe.safe) {
    fail(FailureStage::Goal, 0, *goal_, *goal_, goal_safe);
    return finish(State::GoalInvalid,
                  goal_safe.cause == collision::CollisionCause::OutsideMap
                      ? Reason::GoalOutside
                      : Reason::GoalUnsafe);
  }
  if ((current.position_m - goal_->position_m).stableNorm() <=
      config_.goal_tolerance_m) {
    const auto c = sweep(current, *goal_);
    if (c.safe)
      return finish(State::GoalReached, Reason::ReachedGoal);
    fail(FailureStage::Connector, 0, current, *goal_, c);
  }
  Reason why = Reason::InitialPlan;
  if (candidate) {
    candidate->progress_index = nextWaypoint(*candidate, current.position_m);
    const auto validation_begin = Clock::now();
    const bool full = candidate->validated_revision != out.revision_start;
    out.validation_performed = full;
    if (full)
      ++totals_.validations;
    const auto next = WorldPoint{candidate->path[candidate->progress_index]};
    const auto connector = sweep(current, next);
    bool valid = connector.safe;
    if (!valid)
      fail(FailureStage::Connector, candidate->progress_index, current, next,
           connector);
    if (full) {
      // Never inspect completed prefix, including prefix outside the rolling
      // window.
      for (std::size_t k = candidate->progress_index;
           k < candidate->path.size() && valid; ++k) {
        const auto c = sphere(WorldPoint{candidate->path[k]});
        valid = c.safe;
        if (!valid)
          fail(FailureStage::Waypoint, k, WorldPoint{candidate->path[k]},
               WorldPoint{candidate->path[k]}, c);
      }
      for (std::size_t k = candidate->progress_index;
           k + 1 < candidate->path.size() && valid; ++k) {
        ++out.remaining_edges_checked;
        const auto c = sweep(WorldPoint{candidate->path[k]},
                             WorldPoint{candidate->path[k + 1]});
        valid = c.safe;
        if (!valid)
          fail(FailureStage::Edge, k, WorldPoint{candidate->path[k]},
               WorldPoint{candidate->path[k + 1]}, c);
      }
    }
    out.validation_ms = elapsedMs(validation_begin);
    if (valid && !out.failure) {
      candidate->validated_revision = out.revision_start;
      return finish(State::ValidPath,
                    full ? Reason::RevisionSafe : Reason::UnchangedRevision);
    }
    why = Reason::PathInvalidated;
    candidate.reset();
  } else if ((state_ == State::Blocked ||
              state_ == State::SearchBudgetExceeded ||
              state_ == State::PlanningFailed ||
              state_ == State::GoalInvalid) &&
             last_attempt_revision_ &&
             *last_attempt_revision_ == out.revision_start) {
    return finish(state_, Reason::UnchangedRevision);
  } else if (last_attempt_revision_)
    why = Reason::RetryAfterRevision;
  transition(State::ReplanRequired);
  transition(State::Planning);
  out.replanned = true;
  out.replan_reason = why;
  ++totals_.replans;
  last_attempt_revision_ = out.revision_start;
  out.replan_start_s = secondsNow();
  const auto planning_begin = Clock::now();
  out.planner_result = planner_.plan({current, *goal_, out.revision_start});
  out.replan_ms = elapsedMs(planning_begin);
  out.replan_finish_s = secondsNow();
  const auto &p = *out.planner_result;
  if (p.status == planning::PlanStatus::Success) {
    candidate = ActivePlan{p.path, *goal_, p.map_revision, p.map_revision,
                           p.path.size() > 1 ? 1u : 0u};
    return finish(State::ValidPath, why);
  }
  candidate.reset();
  switch (p.status) {
  case planning::PlanStatus::NoPath:
    return finish(State::Blocked, why);
  case planning::PlanStatus::SearchLimitExceeded:
    return finish(State::SearchBudgetExceeded, Reason::BudgetFailure);
  case planning::PlanStatus::MapChanged:
    return finish(State::MapChanged, Reason::OperationRevisionChanged);
  case planning::PlanStatus::GoalOutsideMap:
    return finish(State::GoalInvalid, Reason::GoalOutside);
  case planning::PlanStatus::GoalUnsafe:
  case planning::PlanStatus::GoalConnectionUnsafe:
    return finish(State::GoalInvalid, Reason::GoalUnsafe);
  case planning::PlanStatus::StartUnsafe:
  case planning::PlanStatus::StartOutsideMap:
    return finish(State::CurrentPoseUnsafe, Reason::CurrentUnsafe);
  default:
    return finish(State::PlanningFailed, Reason::PlannerFailure);
  }
}
} // namespace rm_drone::replanning
