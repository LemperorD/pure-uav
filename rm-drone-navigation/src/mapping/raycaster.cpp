#include "rm_drone/mapping/raycaster.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
namespace rm_drone::mapping {
RayTraversal traverse(const VoxelMap& map, const WorldPoint& origin, const WorldPoint& endpoint) {
    RayTraversal out;
    if (!origin.valid() || !endpoint.valid()) {
        out.error = "ray frame/non-finite coordinates";
        return out;
    }
    if (!map.worldToLattice(origin) || !map.worldToLattice(endpoint)) {
        out.error = "ray exceeds supported world lattice";
        return out;
    }
    out.hit = map.worldToIndex(endpoint);
    const auto oi = map.worldToIndex(origin);
    out.clipped_origin = !oi;
    out.clipped_endpoint = !out.hit;
    const auto lo = map.lower(), hi = map.upper();
    std::array<long double, 3> start{}, dir{}, next{};
    std::array<int, 3> step{};
    long double enter = 0, leave = 1;
    for (int a = 0; a < 3; ++a) {
        start[a] = origin.position_m[a];
        dir[a] = static_cast<long double>(endpoint.position_m[a]) - start[a];
        if (dir[a] == 0) {
            if (start[a] < lo[a] || start[a] >= hi[a]) {
                out.valid = true;
                return out;
            }
        } else {
            long double t1 = (static_cast<long double>(lo[a]) - start[a]) / dir[a];
            long double t2 = (static_cast<long double>(hi[a]) - start[a]) / dir[a];
            if (t1 > t2) std::swap(t1, t2);
            enter = std::max(enter, t1);
            leave = std::min(leave, t2);
        }
    }
    if (enter > leave || (!out.hit && enter >= leave) || leave < 0 || enter > 1) {
        out.valid = true;
        out.hit.reset();
        return out;
    }
    WorldPoint clipped;
    for (int a = 0; a < 3; ++a) clipped.position_m[a] = static_cast<double>(start[a] + enter * dir[a]);
    const auto entry_cell = map.worldToLattice(clipped);
    if (!entry_cell) {
        out.error = "unrepresentable clipped entry";
        out.hit.reset();
        return out;
    }
    Index i{};
    for (int a = 0; a < 3; ++a) {
        long double local = oi ? (*oi)[a] : (*entry_cell)[a] - map.config().lower_cell[a];
        // A clipped entry on the upper plane belongs to the last interior voxel.
        if (!oi) {
            local = std::max(0.0L, std::min(local, static_cast<long double>(map.config().dimensions[a] - 1)));
        }
        if (local < 0 || local >= map.config().dimensions[a]) {
            out.valid = true;
            out.hit.reset();
            return out;
        }
        i[a] = static_cast<int>(local);
        if (dir[a] == 0) {
            step[a] = 0;
            next[a] = std::numeric_limits<long double>::infinity();
        } else {
            step[a] = dir[a] > 0 ? 1 : -1;
            const long double boundary = static_cast<double>(map.config().lower_cell[a] + i[a] + (step[a] > 0 ? 1 : 0)) * map.config().resolution_m;
            next[a] = (boundary - start[a]) / dir[a];
        }
    }
    const auto max_steps = static_cast<std::size_t>(map.config().dimensions[0]) + map.config().dimensions[1] + map.config().dimensions[2] + 4;
    out.voxels.reserve(max_steps);
    for (std::size_t n = 0; n < max_steps; ++n) {
        if (!map.contains(i)) {
            out.valid = true;
            return out;
        }
        out.voxels.push_back(i);
        if (out.hit && i == *out.hit) {
            out.valid = true;
            return out;
        }
        const long double t = std::min({next[0], next[1], next[2]});
        if (t > leave || (!out.hit && t >= leave) || !std::isfinite(t)) {
            out.valid = true;
            return out;
        }
        const long double tolerance = 16 * std::numeric_limits<long double>::epsilon() * std::max(1.0L, std::abs(t));
        for (int a = 0; a < 3; ++a)
            if (next[a] <= t + tolerance) {
                i[a] += step[a];
                const long double boundary = static_cast<double>(map.config().lower_cell[a] + i[a] + (step[a] > 0 ? 1 : 0)) * map.config().resolution_m;
                next[a] = (boundary - start[a]) / dir[a];
            }
    }
    out.voxels.clear();
    out.hit.reset();
    out.error = "traversal safety limit";
    return out;
}
}  // namespace rm_drone::mapping
