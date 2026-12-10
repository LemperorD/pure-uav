#include "rm_drone/planning/grid_astar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
namespace rm_drone::planning {
using collision::CollisionCause;
bool PlannerConfig::valid() const {
    return max_expanded_nodes > 0 && start_neighbor_radius_voxels >= 0 && start_neighbor_radius_voxels <= 1 && (!max_runtime_ms || (std::isfinite(*max_runtime_ms) && *max_runtime_ms > 0));
}
const char* toString(PlanStatus s) {
    switch (s) {
        case PlanStatus::Success:
            return "Success";
        case PlanStatus::InvalidInput:
            return "InvalidInput";
        case PlanStatus::StartUnsafe:
            return "StartUnsafe";
        case PlanStatus::GoalUnsafe:
            return "GoalUnsafe";
        case PlanStatus::StartOutsideMap:
            return "StartOutsideMap";
        case PlanStatus::GoalOutsideMap:
            return "GoalOutsideMap";
        case PlanStatus::StartConnectionUnsafe:
            return "StartConnectionUnsafe";
        case PlanStatus::GoalConnectionUnsafe:
            return "GoalConnectionUnsafe";
        case PlanStatus::NoPath:
            return "NoPath";
        case PlanStatus::MapChanged:
            return "MapChanged";
        case PlanStatus::SearchLimitExceeded:
            return "SearchLimitExceeded";
        case PlanStatus::PathValidationFailed:
            return "PathValidationFailed";
    }
    return "InvalidInput";
}
PathValidation validatePath(const collision::CollisionChecker& c, const std::vector<Eigen::Vector3d>& p) {
    PathValidation v;
    v.revision_start = c.revision();
    bool safe = !p.empty();
    for (const auto& x : p) {
        ++v.node_checks;
        if (!c.checkVehicleSphere(WorldPoint{x}).safe) safe = false;
    }
    for (std::size_t i = 1; i < p.size(); ++i) {
        ++v.edge_checks;
        if (!c.checkVehicleSweep(WorldPoint{p[i - 1]}, WorldPoint{p[i]}).safe) safe = false;
    }
    v.revision_end = c.revision();
    v.safe = safe && v.revision_start == v.revision_end;
    return v;
}
GridAStar::GridAStar(const mapping::OccupancyMap& m, collision::CollisionConfig c, PlannerConfig p) : map_(m), collision_(m, c), config_(p) {
    if (!p.valid()) throw std::invalid_argument("invalid planner configuration");
}
namespace {
struct Cell {
    double g{std::numeric_limits<double>::infinity()};
    std::size_t parent{std::numeric_limits<std::size_t>::max()};
    int8_t safety{-1};
    bool closed{false};
};
struct Open {
    double f, h, g;
    std::size_t id;
};
struct Order {
    bool operator()(const Open& a, const Open& b) const {
        if (a.f != b.f) return a.f > b.f;
        if (a.h != b.h) return a.h > b.h;
        return a.id > b.id;
    }
};
bool same(const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
    return (a.array() == b.array()).all();
}
}  // namespace
PlanResult GridAStar::plan(const PlanRequest& request, bool trace) const {
    const auto begin = Clock::now();
    PlanResult result;
    result.map_revision = collision_.revision();
    auto finish = [&](PlanStatus s) {
        result.revision_end = collision_.revision();
        result.status = result.revision_end != result.map_revision ? PlanStatus::MapChanged : s;
        if (result.status != PlanStatus::Success) {
            result.path.clear();
            result.path_length_m = 0;
            result.path_cost = 0;
            result.final_validation_passed = false;
        }
        result.cache_hits = result.node_cache_hits + result.edge_cache_hits;
        result.runtime_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
        return result;
    };
    if (request.expected_revision && *request.expected_revision != result.map_revision) return finish(PlanStatus::MapChanged);
    if (!request.start.valid() || !request.goal.valid()) return finish(PlanStatus::InvalidInput);
    const auto start_result = collision_.checkVehicleSphere(request.start);
    ++result.collision_node_checks;
    if (!start_result.safe) return finish(start_result.cause == CollisionCause::OutsideMap ? PlanStatus::StartOutsideMap : PlanStatus::StartUnsafe);
    const auto goal_result = collision_.checkVehicleSphere(request.goal);
    ++result.collision_node_checks;
    if (!goal_result.safe) return finish(goal_result.cause == CollisionCause::OutsideMap ? PlanStatus::GoalOutsideMap : PlanStatus::GoalUnsafe);
    const auto start_i = map_.worldToIndex(request.start), goal_i = map_.worldToIndex(request.goal);
    if (!start_i || !goal_i) return finish(PlanStatus::InvalidInput);
    auto start_center = map_.indexToCenter(*start_i);
    const auto goal_center = map_.indexToCenter(*goal_i);
    const auto dimensions = map_.config().dimensions;
    const auto lower = map_.config().lower_cell;
    std::vector<Cell> cells(map_.size());
    auto index = [&](std::size_t id) {
        mapping::Index i{};
        i[0] = int(id % dimensions[0]);
        id /= dimensions[0];
        i[1] = int(id % dimensions[1]);
        i[2] = int(id / dimensions[1]);
        return i;
    };
    auto node_safe = [&](std::size_t id) {
        auto& v = cells[id];
        if (v.safety >= 0) {
            ++result.node_cache_hits;
            return v.safety == 1;
        }
        ++result.collision_node_checks;
        v.safety = collision_.checkVehicleSphere(map_.indexToCenter(index(id))).safe ? 1 : 0;
        return v.safety == 1;
    };
    std::size_t start_id = map_.offset(*start_i);
    const std::size_t goal_id = map_.offset(*goal_i);
    auto alternate_start = [&]() {
        if (config_.start_neighbor_radius_voxels == 0) return false;
        std::vector<std::pair<double, std::size_t>> candidates;
        for (int z = -1; z <= 1; ++z)
            for (int y = -1; y <= 1; ++y)
                for (int x = -1; x <= 1; ++x) {
                    if (!x && !y && !z) continue;
                    mapping::Index n{(*start_i)[0] + x, (*start_i)[1] + y, (*start_i)[2] + z};
                    if (!map_.contains(n)) continue;
                    const auto point = map_.indexToCenter(n);
                    candidates.emplace_back((point.position_m - request.start.position_m).squaredNorm(), map_.offset(n));
                }
        std::sort(candidates.begin(), candidates.end());
        for (const auto& candidate : candidates) {
            if (!node_safe(candidate.second)) continue;
            const auto point = map_.indexToCenter(index(candidate.second));
            ++result.collision_edge_checks;
            if (!collision_.checkVehicleSweep(request.start, point).safe) continue;
            start_id = candidate.second;
            start_center = point;
            result.alternate_start_used = true;
            return true;
        }
        return false;
    };
    if (!node_safe(start_id) && !alternate_start()) return finish(PlanStatus::StartConnectionUnsafe);
    if (!node_safe(goal_id)) return finish(PlanStatus::GoalConnectionUnsafe);
    if (!same(request.start.position_m, start_center.position_m)) {
        ++result.collision_edge_checks;
        if (!collision_.checkVehicleSweep(request.start, start_center).safe && !alternate_start()) return finish(PlanStatus::StartConnectionUnsafe);
    }
    if (!same(request.goal.position_m, goal_center.position_m)) {
        ++result.collision_edge_checks;
        if (!collision_.checkVehicleSweep(goal_center, request.goal).safe) return finish(PlanStatus::GoalConnectionUnsafe);
    }
    auto heuristic = [&](const Eigen::Vector3d& p) { return (p - goal_center.position_m).stableNorm(); };
    const double initial_h = heuristic(start_center.position_m);
    if (!std::isfinite(initial_h)) return finish(PlanStatus::InvalidInput);
    cells[start_id].g = 0;
    std::priority_queue<Open, std::vector<Open>, Order> open;
    open.push({initial_h, initial_h, 0, start_id});
    result.generated_nodes = 1;
    result.open_entries = 1;
    result.open_set_peak = 1;
    bool found = false;
    while (!open.empty()) {
        const auto q = open.top();
        open.pop();
        auto& current = cells[q.id];
        if (q.g != current.g || current.closed) continue;
        if (result.expanded_nodes >= config_.max_expanded_nodes || (config_.max_runtime_ms && std::chrono::duration<double, std::milli>(Clock::now() - begin).count() >= *config_.max_runtime_ms)) return finish(PlanStatus::SearchLimitExceeded);
        current.closed = true;
        ++result.expanded_nodes;
        const auto ci = index(q.id);
        const auto cw = map_.indexToCenter(ci);
        if (trace) result.expanded_trace.push_back({{lower[0] + ci[0], lower[1] + ci[1], lower[2] + ci[2]}, q.g, q.h, q.f});
        if (q.id == goal_id) {
            found = true;
            break;
        }
        for (int dz = -1; dz <= 1; ++dz)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0 && dz == 0) continue;
                    const mapping::Index ni{ci[0] + dx, ci[1] + dy, ci[2] + dz};
                    if (!map_.contains(ni)) continue;
                    const auto id = map_.offset(ni);
                    auto& next = cells[id];
                    const auto nw = map_.indexToCenter(ni);
                    const double cost = (nw.position_m - cw.position_m).stableNorm();
                    const double g = q.g + cost;
                    if (!std::isfinite(g)) return finish(PlanStatus::InvalidInput);
                    if (g >= next.g) continue;
                    if (!node_safe(id)) continue;
                    ++result.collision_edge_checks;
                    if (!collision_.checkVehicleSweep(cw, nw).safe) continue;
                    if (!std::isfinite(next.g)) ++result.generated_nodes;
                    next.g = g;
                    next.parent = q.id;
                    next.closed = false;
                    const double h = heuristic(nw.position_m);
                    if (!std::isfinite(h) || !std::isfinite(g + h)) return finish(PlanStatus::InvalidInput);
                    open.push({g + h, h, g, id});
                    ++result.open_entries;
                    result.open_set_peak = std::max(result.open_set_peak, open.size());
                }
    }
    if (!found) return finish(PlanStatus::NoPath);
    std::vector<Eigen::Vector3d> reverse;
    auto id = goal_id;
    for (std::size_t k = 0; k <= cells.size(); ++k) {
        reverse.push_back(map_.indexToCenter(index(id)).position_m);
        if (id == start_id) break;
        id = cells[id].parent;
        if (id >= cells.size() || k == cells.size()) return finish(PlanStatus::PathValidationFailed);
    }
    result.path.push_back(request.start.position_m);
    for (auto it = reverse.rbegin(); it != reverse.rend(); ++it)
        if (!same(result.path.back(), *it)) result.path.push_back(*it);
    if (!same(result.path.back(), request.goal.position_m)) result.path.push_back(request.goal.position_m);
    result.path_cost = cells[goal_id].g + (request.start.position_m - start_center.position_m).stableNorm() + (request.goal.position_m - goal_center.position_m).stableNorm();
    for (std::size_t k = 1; k < result.path.size(); ++k) result.path_length_m += (result.path[k] - result.path[k - 1]).stableNorm();
    const auto validation = validatePath(collision_, result.path);
    result.final_node_checks = validation.node_checks;
    result.final_edge_checks = validation.edge_checks;
    result.collision_node_checks += validation.node_checks;
    result.collision_edge_checks += validation.edge_checks;
    result.final_validation_passed = validation.safe;
    if (!validation.safe || !std::isfinite(result.path_cost) || !std::isfinite(result.path_length_m)) return finish(PlanStatus::PathValidationFailed);
    return finish(PlanStatus::Success);
}
}  // namespace rm_drone::planning
