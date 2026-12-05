#include "rm_drone/trajectory/path_shortcut.hpp"

#include <chrono>
#include <cmath>
namespace rm_drone::trajectory {
const char* toString(ShortcutStatus s) {
    switch (s) {
        case ShortcutStatus::Success:
            return "Success";
        case ShortcutStatus::EmptyPath:
            return "EmptyPath";
        case ShortcutStatus::InvalidInput:
            return "InvalidInput";
        case ShortcutStatus::UnsafeInput:
            return "UnsafeInput";
        case ShortcutStatus::PathValidationFailed:
            return "PathValidationFailed";
        case ShortcutStatus::MapChanged:
            return "MapChanged";
        case ShortcutStatus::InvariantViolation:
            return "InvariantViolation";
    }
    return "InvalidInput";
}
PathShortcutter::PathShortcutter(const mapping::OccupancyMap& map, collision::CollisionConfig config) : checker_(map, config) {
}
ShortcutResult PathShortcutter::shortcut(const std::vector<Eigen::Vector3d>& path, std::optional<uint64_t> expected, ShortcutHooks hooks, bool trace) const {
    const auto begin = std::chrono::steady_clock::now();
    ShortcutResult r;
    r.original_path = path;
    r.original_waypoints = path.size();
    r.map_revision = checker_.revision();
    auto finish = [&](ShortcutStatus status, bool commit_hook = false) {
        if (commit_hook && hooks.before_commit) hooks.before_commit();
        r.revision_end = checker_.revision();
        r.status = r.revision_end != r.map_revision ? ShortcutStatus::MapChanged : status;
        if (r.status != ShortcutStatus::Success) {
            r.shortcut_path.clear();
            r.selected_indices.clear();
            r.shortcut_waypoints = 0;
            r.shortcut_length = 0;
        }
        r.shortcut_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
        return r;
    };
    if (path.empty()) return finish(ShortcutStatus::EmptyPath);
    for (const auto& p : path)
        if (!p.allFinite()) return finish(ShortcutStatus::InvalidInput);
    for (std::size_t k = 1; k < path.size(); ++k) r.original_length += (path[k] - path[k - 1]).stableNorm();
    if (!std::isfinite(r.original_length)) return finish(ShortcutStatus::InvalidInput);
    if (expected && *expected != r.map_revision) return finish(ShortcutStatus::MapChanged);
    auto query = [&](QueryStage stage, QueryKind kind, std::size_t a, std::size_t b, bool terminal) {
        collision::CollisionResult q;
        if (kind == QueryKind::Sphere) {
            ++r.sphere_queries;
            q = checker_.checkVehicleSphere(collision::WorldPoint{path[a]});
        } else {
            ++r.sweep_queries;
            q = checker_.checkVehicleSweep(collision::WorldPoint{path[a]}, collision::WorldPoint{path[b]});
        }
        if (trace) r.query_trace.push_back({stage, kind, a, b, q.safe, q.cause, q.revision});
        if (!q.safe && terminal) r.failure = CollisionFailure{stage, kind, a, b, q};
        return q.safe && q.revision == r.map_revision;
    };
    // Deliberately audit the WHOLE input, including duplicates. Unsafe input is
    // rejected even if a skipped intermediate vertex could have been avoided.
    for (std::size_t k = 0; k < path.size(); ++k)
        if (!query(QueryStage::Input, QueryKind::Sphere, k, k, true)) return finish(ShortcutStatus::UnsafeInput);
    for (std::size_t k = 1; k < path.size(); ++k)
        if (!query(QueryStage::Input, QueryKind::Sweep, k - 1, k, true)) return finish(ShortcutStatus::UnsafeInput);
    std::vector<std::size_t> unique{0};
    for (std::size_t k = 1; k < path.size(); ++k) {
        if (path[k] != path[unique.back()])
            unique.push_back(k);
        else if (k + 1 == path.size() && unique.size() > 1)
            unique.back() = k;
    }
    r.selected_indices.push_back(0);
    std::size_t i = 0;
    while (i + 1 < unique.size()) {
        std::size_t chosen = i + 1;
        bool found = false;
        for (std::size_t j = unique.size() - 1; j > i + 1; --j) {
            if (query(QueryStage::Search, QueryKind::Sweep, unique[i], unique[j], false)) {
                chosen = j;
                found = true;
                break;
            }
        }
        // Never trust the fallback: use the same formal vehicle sweep.
        if (!found && !query(QueryStage::Search, QueryKind::Sweep, unique[i], unique[chosen], true)) return finish(ShortcutStatus::PathValidationFailed);
        // A safe zero-length shortcut can skip a loop. Advance the input index
        // without appending a coincident output vertex (numeric exact equality).
        if (path[unique[chosen]] != path[r.selected_indices.back()]) r.selected_indices.push_back(unique[chosen]);
        i = chosen;
    }
    // Fresh final audit; neither input validation nor successful search is a
    // cache.
    for (auto k : r.selected_indices)
        if (!query(QueryStage::Final, QueryKind::Sphere, k, k, true)) return finish(ShortcutStatus::PathValidationFailed);
    for (std::size_t k = 1; k < r.selected_indices.size(); ++k)
        if (!query(QueryStage::Final, QueryKind::Sweep, r.selected_indices[k - 1], r.selected_indices[k], true)) return finish(ShortcutStatus::PathValidationFailed);
    for (auto k : r.selected_indices) r.shortcut_path.push_back(path[k]);
    r.shortcut_waypoints = r.shortcut_path.size();
    for (std::size_t k = 1; k < r.shortcut_path.size(); ++k) r.shortcut_length += (r.shortcut_path[k] - r.shortcut_path[k - 1]).stableNorm();
    if (r.shortcut_path.front() != path.front() || r.shortcut_path.back() != path.back() || r.shortcut_waypoints > path.size() || !std::isfinite(r.shortcut_length) || r.shortcut_length > r.original_length + length_epsilon_m) return finish(ShortcutStatus::InvariantViolation);
    return finish(ShortcutStatus::Success, true);
}
}  // namespace rm_drone::trajectory
