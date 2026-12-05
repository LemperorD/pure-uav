#include "rm_drone/trajectory/path_smoothing.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
namespace rm_drone::trajectory {
bool SmoothingConfig::valid() const {
    return std::isfinite(requested_radius) && std::isfinite(minimum_radius) && requested_radius >= minimum_radius && minimum_radius > 0 && std::isfinite(radius_shrink_factor) && radius_shrink_factor > 0 && radius_shrink_factor < 1 && max_shrink_steps <= 64 && std::isfinite(trim_fraction) &&
           trim_fraction > 0 && trim_fraction <= .49 && std::isfinite(straight_angle_epsilon) && straight_angle_epsilon > 0 && straight_angle_epsilon < .1 && std::isfinite(uturn_angle_epsilon) && uturn_angle_epsilon > 0 && uturn_angle_epsilon < .1 && std::isfinite(degenerate_length_epsilon) &&
           degenerate_length_epsilon > 0 && std::isfinite(max_arc_sagitta) && max_arc_sagitta > 0 && max_arc_subdivisions > 0 && max_arc_subdivisions <= 1048576;
}
const char* toString(SmoothStatus s) {
    switch (s) {
        case SmoothStatus::Success:
            return "Success";
        case SmoothStatus::InvalidInput:
            return "InvalidInput";
        case SmoothStatus::EmptyPath:
            return "EmptyPath";
        case SmoothStatus::UnsafeInput:
            return "UnsafeInput";
        case SmoothStatus::MapChanged:
            return "MapChanged";
        case SmoothStatus::InvariantViolation:
            return "InvariantViolation";
        case SmoothStatus::InternalError:
            return "InternalError";
    }
    return "InternalError";
}
const char* toString(CornerStatus s) {
    switch (s) {
        case CornerStatus::Rounded:
            return "Rounded";
        case CornerStatus::Collinear:
            return "Collinear";
        case CornerStatus::UnsafeFallback:
            return "UnsafeFallback";
        case CornerStatus::GeometricFallback:
            return "GeometricFallback";
        case CornerStatus::DegenerateFallback:
            return "DegenerateFallback";
    }
    return "GeometricFallback";
}
namespace {
collision::CollisionConfig inflatedConfig(collision::CollisionConfig cc, SmoothingConfig cfg) {
    if (!cfg.valid()) throw std::invalid_argument("invalid smoothing configuration");
    cc.safety_margin_m += cfg.max_arc_sagitta;
    if (!cc.valid()) throw std::invalid_argument("invalid inflated collision configuration");
    return cc;
}
bool discretize(CircularArc& a, const SmoothingConfig& cfg, std::vector<Eigen::Vector3d>& points) {
    if (!a.start.allFinite() || !a.end.allFinite() || !a.center.allFinite() || !a.plane_normal.allFinite() || !std::isfinite(a.radius) || a.radius <= 0 || !std::isfinite(a.sweep_angle) || a.sweep_angle <= 0) return false;
    const double scale = std::max({1., a.start.cwiseAbs().maxCoeff(), a.end.cwiseAbs().maxCoeff(), a.center.cwiseAbs().maxCoeff(), a.radius});
    a.roundoff_allowance_m = 256 * std::numeric_limits<double>::epsilon() * scale;
    if (a.roundoff_allowance_m > cfg.max_arc_sagitta / 8) return false;
    const Eigen::Vector3d radial = a.start - a.center;
    const double radial_norm = radial.stableNorm();
    if (a.radius <= a.roundoff_allowance_m || radial_norm <= 0 || !std::isfinite(radial_norm) || !std::isfinite(1 / a.radius)) return false;
    const auto e = (radial / radial_norm).eval();
    const auto f = a.plane_normal.cross(e).eval();
    const Eigen::Vector3d expected_start = a.center + a.radius * e;
    const Eigen::Vector3d expected_end = a.center + a.radius * (e * std::cos(a.sweep_angle) + f * std::sin(a.sweep_angle));
    if (std::abs(a.plane_normal.norm() - 1) > 1e-10 || std::abs(e.dot(a.plane_normal)) > 1e-10 || (expected_start - a.start).norm() > a.roundoff_allowance_m || (expected_end - a.end).norm() > a.roundoff_allowance_m) return false;
    std::size_t n = 1;
    auto sagitta = [&](std::size_t subdivisions) {
        const double sine = std::sin(a.sweep_angle / (4 * double(subdivisions)));
        return 2 * a.radius * sine * sine;  // Stable equivalent of R*(1-cos(alpha/2)).
    };
    while (sagitta(n) > cfg.max_arc_sagitta / 2) {
        if (n > cfg.max_arc_subdivisions / 2) return false;
        n *= 2;
    }
    a.subdivision_count = n;
    a.sagitta_bound_m = sagitta(n) + 2 * a.roundoff_allowance_m;
    if (a.sagitta_bound_m > cfg.max_arc_sagitta) return false;
    points.clear();
    points.reserve(n + 1);
    points.push_back(a.start);
    for (std::size_t k = 1; k < n; ++k) {
        const double t = a.sweep_angle * double(k) / double(n);
        auto p = (a.center + a.radius * (e * std::cos(t) + f * std::sin(t))).eval();
        if (!p.allFinite()) return false;
        points.push_back(p);
    }
    points.push_back(a.end);
    return true;
}
}  // namespace
GeometricPathSmoother::GeometricPathSmoother(const mapping::OccupancyMap& map, collision::CollisionConfig cc, SmoothingConfig cfg) : config_(cfg), normal_(map, cc), inflated_(map, inflatedConfig(cc, cfg)) {
}
SmoothResult GeometricPathSmoother::smooth(const std::vector<Eigen::Vector3d>& path, std::optional<uint64_t> expected, SmoothingHooks hooks, bool trace) const {
    const auto begin = std::chrono::steady_clock::now();
    SmoothResult r;
    r.original_path = path;
    r.revision_start = normal_.revision();
    r.vehicle_collision_radius = normal_.effectiveRadius();
    r.arc_validation_radius = inflated_.effectiveRadius();
    r.configured_arc_sagitta = config_.max_arc_sagitta;
    auto finish = [&](SmoothStatus status, bool commit = false) {
        if (commit && hooks.before_commit) hooks.before_commit();
        r.revision_end = normal_.revision();
        r.status = r.revision_end != r.revision_start ? SmoothStatus::MapChanged : status;
        if (r.status != SmoothStatus::Success) {
            r.segments.clear();
            r.audit_polyline.clear();
            r.smoothed_length = 0;
            r.rounded_corners = 0;
            r.retained_corners = 0;
            r.arc_subdivision_count = 0;
            r.minimum_arc_radius = 0;
            r.maximum_curvature = 0;
        }
        r.smoothing_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
        return r;
    };
    if (path.empty()) return finish(SmoothStatus::EmptyPath);
    for (const auto& p : path)
        if (!p.allFinite()) return finish(SmoothStatus::InvalidInput);
    for (std::size_t k = 1; k < path.size(); ++k) r.original_length += (path[k] - path[k - 1]).stableNorm();
    if (!std::isfinite(r.original_length)) return finish(SmoothStatus::InvalidInput);
    if (expected && *expected != r.revision_start) return finish(SmoothStatus::MapChanged);
    auto query = [&](SmoothStage stage, SmoothQueryKind kind, std::size_t corner, std::size_t attempt, std::size_t segment, std::size_t chord, const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
        collision::CollisionResult q;
        if (kind == SmoothQueryKind::Sphere) {
            ++r.queries.sphere;
            q = normal_.checkVehicleSphere(collision::WorldPoint{a});
        } else if (kind == SmoothQueryKind::NormalSweep) {
            ++r.queries.normal_sweep;
            q = normal_.checkVehicleSweep(collision::WorldPoint{a}, collision::WorldPoint{b});
        } else {
            ++r.queries.inflated_arc_sweep;
            q = inflated_.checkVehicleSweep(collision::WorldPoint{a}, collision::WorldPoint{b});
        }
        if (trace) r.query_trace.push_back({stage, kind, corner, attempt, segment, chord, a, b, kind == SmoothQueryKind::InflatedArcSweep ? inflated_.effectiveRadius() : normal_.effectiveRadius(), q.safe, q.cause, q.revision});
        return q;
    };
    auto fail = [&](SmoothStage stage, SmoothQueryKind kind, std::size_t corner, std::size_t segment, std::size_t chord, const collision::CollisionResult& q) { return SmoothCollisionFailure{stage, kind, corner, segment, chord, q}; };
    for (std::size_t k = 0; k < path.size(); ++k) {
        auto q = query(SmoothStage::Input, SmoothQueryKind::Sphere, k, 0, k, 0, path[k], path[k]);
        if (!q.safe || q.revision != r.revision_start) {
            r.failure = fail(SmoothStage::Input, SmoothQueryKind::Sphere, k, k, 0, q);
            return finish(SmoothStatus::UnsafeInput);
        }
    }
    for (std::size_t k = 1; k < path.size(); ++k) {
        auto q = query(SmoothStage::Input, SmoothQueryKind::NormalSweep, k, 0, k - 1, 0, path[k - 1], path[k]);
        if (!q.safe || q.revision != r.revision_start) {
            r.failure = fail(SmoothStage::Input, SmoothQueryKind::NormalSweep, k, k - 1, 0, q);
            return finish(SmoothStatus::UnsafeInput);
        }
    }
    std::vector<std::optional<CircularArc>> accepted(path.size());
    for (std::size_t i = 1; i + 1 < path.size(); ++i) {
        CornerResult c;
        c.index = i;
        c.position = path[i];
        c.requested_radius = config_.requested_radius;
        const Eigen::Vector3d left = path[i] - path[i - 1], right = path[i + 1] - path[i];
        const double l1 = left.stableNorm(), l2 = right.stableNorm();
        if (l1 <= config_.degenerate_length_epsilon || l2 <= config_.degenerate_length_epsilon)
            c.result = CornerStatus::DegenerateFallback;
        else {
            const Eigen::Vector3d u1 = left / l1, u2 = right / l2, cross = u1.cross(u2);
            const double cross_norm = cross.norm(), dot = std::clamp(u1.dot(u2), -1., 1.);
            c.turn_angle = std::atan2(cross_norm, dot);  // Stable acos-equivalent at 0/pi.
            if (c.turn_angle < config_.straight_angle_epsilon)
                c.result = CornerStatus::Collinear;
            else if (std::acos(-1.) - c.turn_angle < config_.uturn_angle_epsilon)
                c.result = CornerStatus::GeometricFallback;
            else {
                const double tangent = std::tan(c.turn_angle / 2);
                c.geometric_max_radius = config_.trim_fraction * std::min(l1, l2) / tangent;
                double radius = std::min(config_.requested_radius, c.geometric_max_radius);
                c.result = CornerStatus::GeometricFallback;
                if (std::isfinite(radius) && radius >= config_.minimum_radius && cross_norm > 0) {
                    const Eigen::Vector3d normal = cross / cross_norm;
                    for (std::size_t step = 0; step <= config_.max_shrink_steps && radius >= config_.minimum_radius; ++step) {
                        c.shrink_attempts = step;
                        ++c.radius_trials;
                        const double trim = radius * tangent;
                        CircularArc arc;
                        arc.start = path[i] - trim * u1;
                        arc.end = path[i] + trim * u2;
                        arc.center = arc.start + radius * normal.cross(u1);
                        arc.plane_normal = normal;
                        arc.radius = radius;
                        arc.sweep_angle = c.turn_angle;
                        std::vector<Eigen::Vector3d> points;
                        if (!discretize(arc, config_, points)) {
                            c.result = CornerStatus::GeometricFallback;
                            break;
                        }
                        bool safe = true;
                        for (std::size_t k = 1; k < points.size(); ++k) {
                            auto q = query(SmoothStage::Candidate, SmoothQueryKind::InflatedArcSweep, i, step, 0, k - 1, points[k - 1], points[k]);
                            if (!q.safe || q.revision != r.revision_start) {
                                safe = false;
                                c.collision_failure = fail(SmoothStage::Candidate, SmoothQueryKind::InflatedArcSweep, i, 0, k - 1, q);
                                break;
                            }
                        }
                        if (safe) {
                            accepted[i] = arc;
                            c.result = CornerStatus::Rounded;
                            c.accepted_radius = radius;
                            break;
                        }
                        c.result = CornerStatus::UnsafeFallback;
                        radius *= config_.radius_shrink_factor;
                    }
                }
            }
        }
        if (c.result == CornerStatus::Rounded)
            ++r.rounded_corners;
        else
            ++r.retained_corners;
        r.corners.push_back(c);
    }
    Eigen::Vector3d cursor = path.front();
    auto line = [&](const Eigen::Vector3d& end) {
        if (cursor != end) r.segments.push_back(LineSegment{cursor, end});
        cursor = end;
    };
    for (std::size_t i = 1; i + 1 < path.size(); ++i) {
        if (accepted[i]) {
            line(accepted[i]->start);
            r.segments.push_back(*accepted[i]);
            cursor = accepted[i]->end;
        } else
            line(path[i]);
    }
    line(path.back());
    if (r.segments.empty()) r.segments.push_back(LineSegment{path.front(), path.back()});
    r.audit_polyline.push_back(path.front());
    auto append = [&](const Eigen::Vector3d& p) {
        if (r.audit_polyline.back() != p) r.audit_polyline.push_back(p);
    };
    cursor = path.front();
    for (std::size_t i = 0; i < r.segments.size(); ++i) {
        Eigen::Vector3d start, end;
        std::vector<Eigen::Vector3d> points;
        bool is_arc = std::holds_alternative<CircularArc>(r.segments[i]);
        if (!is_arc) {
            const auto& s = std::get<LineSegment>(r.segments[i]);
            start = s.start;
            end = s.end;
            points = {start, end};
            r.smoothed_length += (end - start).stableNorm();
        } else {
            auto& a = std::get<CircularArc>(r.segments[i]);
            start = a.start;
            end = a.end;
            if (!discretize(a, config_, points)) return finish(SmoothStatus::InternalError);
            r.smoothed_length += a.radius * a.sweep_angle;
            r.arc_subdivision_count += a.subdivision_count;
            if (!r.minimum_arc_radius || a.radius < r.minimum_arc_radius) r.minimum_arc_radius = a.radius;
            r.maximum_curvature = std::max(r.maximum_curvature, 1 / a.radius);
        }
        if (cursor != start) return finish(SmoothStatus::InvariantViolation);
        for (auto p : {start, end}) {
            auto q = query(SmoothStage::Final, SmoothQueryKind::Sphere, 0, 0, i, 0, p, p);
            if (!q.safe || q.revision != r.revision_start) {
                r.failure = fail(SmoothStage::Final, SmoothQueryKind::Sphere, 0, i, 0, q);
                return finish(SmoothStatus::InternalError);
            }
        }
        const auto kind = is_arc ? SmoothQueryKind::InflatedArcSweep : SmoothQueryKind::NormalSweep;
        for (std::size_t k = 1; k < points.size(); ++k) {
            auto q = query(SmoothStage::Final, kind, 0, 0, i, k - 1, points[k - 1], points[k]);
            if (!q.safe || q.revision != r.revision_start) {
                r.failure = fail(SmoothStage::Final, kind, 0, i, k - 1, q);
                return finish(SmoothStatus::InternalError);
            }
            append(points[k]);
        }
        cursor = end;
    }
    if (cursor != path.back() || !std::isfinite(r.smoothed_length) || r.smoothed_length > r.original_length + length_epsilon_m) return finish(SmoothStatus::InvariantViolation);
    return finish(SmoothStatus::Success, true);
}
}  // namespace rm_drone::trajectory
