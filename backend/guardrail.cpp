#include "guardrail.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace rs {

namespace {

constexpr double kEps = 1e-6;

std::string fmt2(double v) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << v;
    return oss.str();
}

// Analytical Liang-Barsky slab intersection test between segment [a, b] and rect
bool segment_intersects_rect(const Vec2& a, const Vec2& b, const RectZone& rect) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;

    double t_min = 0.0;
    double t_max = 1.0;

    auto clip = [&](double p, double q) -> bool {
        if (std::abs(p) < 1e-12) {
            return q >= 0.0;
        }
        const double t = q / p;
        if (p < 0.0) {
            if (t > t_max) return false;
            if (t > t_min) t_min = t;
        } else {
            if (t < t_min) return false;
            if (t < t_max) t_max = t;
        }
        return true;
    };

    if (!clip(-dx, a.x - rect.min_x())) return false;
    if (!clip( dx, rect.max_x() - a.x)) return false;
    if (!clip(-dy, a.y - rect.min_y())) return false;
    if (!clip( dy, rect.max_y() - a.y)) return false;
    return t_min <= t_max;
}

} // namespace

// =============================================================================
// Geometry Primitives
// =============================================================================

double Guardrail::point_to_segment_distance(const Vec2& p, const Vec2& a, const Vec2& b) {
    const double vx = b.x - a.x;
    const double vy = b.y - a.y;
    const double len_sq = vx * vx + vy * vy;
    if (len_sq < 1e-12) {
        return p.distance_to(a);
    }
    const double t = std::clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / len_sq, 0.0, 1.0);
    const Vec2 proj{a.x + t * vx, a.y + t * vy};
    return p.distance_to(proj);
}

double Guardrail::segment_to_rect_distance(const Vec2& a, const Vec2& b, const RectZone& rect) {
    if (segment_intersects_rect(a, b, rect)) {
        return 0.0;
    }

    // For non-intersecting segment and axis-aligned rectangle in 2D, the minimum distance
    // is achieved either at a segment endpoint to the rectangle, or at a rectangle corner to the segment.
    double min_d = std::min(rect.distance_to_edge(a), rect.distance_to_edge(b));

    const Vec2 corners[4] = {
        {rect.min_x(), rect.min_y()},
        {rect.max_x(), rect.min_y()},
        {rect.max_x(), rect.max_y()},
        {rect.min_x(), rect.max_y()}
    };
    for (const auto& c : corners) {
        min_d = std::min(min_d, point_to_segment_distance(c, a, b));
    }
    return min_d;
}

double Guardrail::point_to_wall_clearance(const Vec2& p, double world_width, double world_height) {
    return std::min({p.x, world_width - p.x, p.y, world_height - p.y});
}

// =============================================================================
// Deterministic Speed Precedence Logic
// =============================================================================

SpeedLimitInfo Guardrail::compute_effective_speed_limit(
    const std::vector<CargoItem>& tray,
    double min_person_dist_m)
{
    SpeedLimitInfo info;

    // Collect union of physical tags across ALL items currently loaded on the tray
    for (const auto& item : tray) {
        for (const auto tag : item.physics_tags) {
            switch (tag) {
                case PhysicsTag::TIME_CRITICAL:   info.has_time_critical   = true; break;
                case PhysicsTag::FRAGILE_HEAVY:   info.has_fragile_heavy   = true; break;
                case PhysicsTag::SPILL_SENSITIVE: info.has_spill_sensitive = true; break;
                case PhysicsTag::STANDARD:        break;
            }
        }
    }

    // 1. Cargo physics limit (strictest cargo tag wins)
    if (info.has_spill_sensitive) {
        info.cargo_max_speed_mps   = constants::MAX_SPEED_SPILL_SENSITIVE; // 0.4 m/s (overrides TIME_CRITICAL & FRAGILE_HEAVY)
        info.cargo_limiting_factor = "SPILL_SENSITIVE";
    } else if (info.has_fragile_heavy) {
        info.cargo_max_speed_mps   = constants::MAX_SPEED_FRAGILE_HEAVY;   // 0.6 m/s (overrides TIME_CRITICAL & STANDARD)
        info.cargo_limiting_factor = "FRAGILE_HEAVY";
    } else if (info.has_time_critical) {
        info.cargo_max_speed_mps   = constants::MAX_SPEED_TIME_CRITICAL;   // 1.5 m/s (only if no delicate physics tags)
        info.cargo_limiting_factor = "TIME_CRITICAL";
    } else {
        info.cargo_max_speed_mps   = constants::MAX_SPEED_STANDARD;        // 1.2 m/s (empty or STANDARD)
        info.cargo_limiting_factor = "STANDARD";
    }

    // 2. Person proximity limit (strictest overall limit wins: safety always overrides urgency)
    info.person_slowdown_active = (min_person_dist_m < constants::PERSON_SLOWDOWN_DIST - kEps);
    info.person_stop_active     = (min_person_dist_m < constants::PERSON_MIN_SAFETY_DIST - kEps);

    if (info.person_slowdown_active && constants::MAX_SPEED_NEAR_PERSON < info.cargo_max_speed_mps) {
        info.cruising_max_speed_mps = constants::MAX_SPEED_NEAR_PERSON;    // 0.5 m/s overrides TIME_CRITICAL / STANDARD / FRAGILE_HEAVY
        info.limiting_factor        = "PERSON_PROXIMITY";
    } else {
        info.cruising_max_speed_mps = info.cargo_max_speed_mps;            // e.g. SPILL_SENSITIVE 0.4 m/s stays stricter than 0.5 m/s
        info.limiting_factor        = info.cargo_limiting_factor;
    }

    if (info.person_stop_active) {
        info.effective_max_speed_mps = 0.0;
        info.limiting_factor         = "PERSON_SAFETY_STOP";
    } else {
        info.effective_max_speed_mps = info.cruising_max_speed_mps;
    }

    return info;
}

// =============================================================================
// Stage 1: Pre-Flight Guardrail Check
// =============================================================================

GuardrailResult Guardrail::check_pre_flight(
    const ActionPlan& plan,
    const WorldPerception& perception,
    bool require_final_target)
{
    GuardrailResult result;
    result.stage          = GuardrailStage::PRE_FLIGHT;
    result.runtime_action = RuntimeShieldAction::CONTINUE;

    // 0. Structural sanity checks
    if (plan.waypoints.empty()) {
        result.violations.push_back(GuardrailViolation{
            GuardrailViolationCode::INVALID_PLAN_FORMAT,
            "Wegpunkt-Plan ist leer.",
            "plan",
            -1,
            0.0,
            1.0
        });
    }
    if (!std::isfinite(plan.target_speed_mps) || plan.target_speed_mps <= 0.0) {
        result.violations.push_back(GuardrailViolation{
            GuardrailViolationCode::INVALID_PLAN_FORMAT,
            "Ungültige Zielgeschwindigkeit (" + fmt2(plan.target_speed_mps) + " m/s); muss > 0.0 m/s sein.",
            "plan",
            -1,
            plan.target_speed_mps,
            0.01
        });
    }
    for (std::size_t i = 0; i < plan.waypoints.size(); ++i) {
        if (!std::isfinite(plan.waypoints[i].x) || !std::isfinite(plan.waypoints[i].y)) {
            result.violations.push_back(GuardrailViolation{
                GuardrailViolationCode::INVALID_PLAN_FORMAT,
                "Wegpunkt " + std::to_string(i) + " enthält ungültige Koordinaten (NaN/Inf).",
                "plan",
                static_cast<int>(i),
                0.0,
                0.0
            });
        }
    }

    if (!result.violations.empty()) {
        result.approved = false;
        result.status   = GuardrailStatus::REJECTED;
        return result;
    }

    const auto& map          = perception.static_map;
    const double robot_r     = perception.robot.radius;
    const Vec2 robot_pos     = perception.robot.position();

    // Build full polyline: p[0] = current robot position, p[1..N] = planned waypoints
    std::vector<Vec2> path;
    path.reserve(plan.waypoints.size() + 1);
    path.push_back(robot_pos);
    for (const auto& wp : plan.waypoints) {
        path.push_back(wp);
    }

    // 1. Wall collision checks (every planned waypoint must keep >= robot_radius clearance)
    for (std::size_t i = 0; i < plan.waypoints.size(); ++i) {
        const double clearance = point_to_wall_clearance(plan.waypoints[i], map.world_width, map.world_height);
        if (clearance < robot_r - kEps) {
            result.violations.push_back(GuardrailViolation{
                GuardrailViolationCode::WALL_COLLISION,
                "Wegpunkt " + std::to_string(i) + " (" + fmt2(plan.waypoints[i].x) + ", " +
                    fmt2(plan.waypoints[i].y) + ") kollidiert mit der Wand (Abstand " +
                    fmt2(clearance) + " m < " + fmt2(robot_r) + " m).",
                "wall",
                static_cast<int>(i),
                clearance,
                robot_r
            });
        }
    }

    // 2. Table collision checks across all path segments
    for (std::size_t seg = 0; seg + 1 < path.size(); ++seg) {
        for (const auto& table : map.tables) {
            const double dist = segment_to_rect_distance(path[seg], path[seg + 1], table.to_rect());
            if (dist < robot_r - kEps) {
                result.violations.push_back(GuardrailViolation{
                    GuardrailViolationCode::TABLE_COLLISION,
                    "Wegsegment " + std::to_string(seg) + "->" + std::to_string(seg + 1) +
                        " kollidiert mit " + table.label + " ('" + table.id +
                        "', Abstand " + fmt2(dist) + " m < " + fmt2(robot_r) + " m).",
                    table.id,
                    static_cast<int>(seg),
                    dist,
                    robot_r
                });
            }
        }
    }

    // 3. Person safety radius check (>= 2.0 m) across currently VISIBLE persons only
    double min_person_dist_overall = std::numeric_limits<double>::infinity();
    for (const auto& person : perception.visible_persons) {
        const Vec2 p_pos       = person.position();
        const double start_dist = robot_pos.distance_to(p_pos);
        min_person_dist_overall = std::min(min_person_dist_overall, start_dist);

        for (std::size_t seg = 0; seg + 1 < path.size(); ++seg) {
            const double seg_dist = point_to_segment_distance(p_pos, path[seg], path[seg + 1]);
            min_person_dist_overall = std::min(min_person_dist_overall, seg_dist);

            // Special case for recovery/escape replanning right after a Runtime Shield E-stop:
            // If the robot is ALREADY inside 2.0 m at seg == 0, allow seg 0 ONLY if it moves
            // strictly away from the person and does not get closer.
            if (seg == 0 && start_dist < constants::PERSON_MIN_SAFETY_DIST - kEps) {
                const Vec2 move_dir = path[1] - path[0];
                const Vec2 away_dir = path[0] - p_pos;
                const double dot    = move_dir.x * away_dir.x + move_dir.y * away_dir.y;
                const double end_dist = path[1].distance_to(p_pos);
                const bool valid_escape = (dot > 0.0) && (end_dist >= start_dist + 0.10) &&
                                          (seg_dist >= start_dist - kEps);
                if (!valid_escape) {
                    result.violations.push_back(GuardrailViolation{
                        GuardrailViolationCode::PERSON_SAFETY_VIOLATION,
                        "Fluchtsegment 0->1 vergrößert den Abstand zu '" + person.id +
                            "' nicht sicher (Start " + fmt2(start_dist) + " m, Ende " +
                            fmt2(end_dist) + " m, Limit " + fmt2(constants::PERSON_MIN_SAFETY_DIST) + " m).",
                        person.id,
                        0,
                        end_dist,
                        constants::PERSON_MIN_SAFETY_DIST
                    });
                }
            } else if (seg_dist < constants::PERSON_MIN_SAFETY_DIST - kEps) {
                result.violations.push_back(GuardrailViolation{
                    GuardrailViolationCode::PERSON_SAFETY_VIOLATION,
                    "Wegsegment " + std::to_string(seg) + "->" + std::to_string(seg + 1) +
                        " unterschreitet Personen-Sicherheitsradius bei '" + person.id +
                        "' (Abstand " + fmt2(seg_dist) + " m < " +
                        fmt2(constants::PERSON_MIN_SAFETY_DIST) + " m).",
                    person.id,
                    static_cast<int>(seg),
                    seg_dist,
                    constants::PERSON_MIN_SAFETY_DIST
                });
            }
        }
    }

    // 4. Speed limit check (strictest of cargo physics AND person proximity < 3.5 m)
    const SpeedLimitInfo speed_info = compute_effective_speed_limit(
        perception.memory.tray,
        min_person_dist_overall);

    result.effective_max_speed_mps = speed_info.cruising_max_speed_mps;
    result.limiting_factor         = (speed_info.person_slowdown_active &&
                                      constants::MAX_SPEED_NEAR_PERSON < speed_info.cargo_max_speed_mps)
                                         ? "PERSON_PROXIMITY"
                                         : speed_info.cargo_limiting_factor;

    if (plan.target_speed_mps > speed_info.cruising_max_speed_mps + kEps) {
        const bool person_is_strictest =
            speed_info.person_slowdown_active &&
            (constants::MAX_SPEED_NEAR_PERSON < speed_info.cargo_max_speed_mps);

        if (person_is_strictest) {
            std::string reason = "Geplante Geschwindigkeit " + fmt2(plan.target_speed_mps) +
                " m/s überschreitet Sicherheitslimit " + fmt2(speed_info.cruising_max_speed_mps) +
                " m/s (Person innerhalb " + fmt2(constants::PERSON_SLOWDOWN_DIST) + " m";
            if (speed_info.has_time_critical) {
                reason += "; Sicherheit überschreibt TIME_CRITICAL";
            }
            reason += ").";

            result.violations.push_back(GuardrailViolation{
                GuardrailViolationCode::SPEED_EXCEEDS_PERSON_LIMIT,
                reason,
                "person_proximity",
                -1,
                plan.target_speed_mps,
                speed_info.cruising_max_speed_mps
            });
        } else {
            std::string reason = "Geplante Geschwindigkeit " + fmt2(plan.target_speed_mps) +
                " m/s überschreitet Ladungslimit " + fmt2(speed_info.cruising_max_speed_mps) +
                " m/s (Limit: " + speed_info.cargo_limiting_factor;
            if (speed_info.has_spill_sensitive && speed_info.has_time_critical) {
                reason += " überschreibt TIME_CRITICAL";
            } else if (speed_info.has_fragile_heavy && speed_info.has_time_critical) {
                reason += " überschreibt TIME_CRITICAL";
            }
            reason += ").";

            result.violations.push_back(GuardrailViolation{
                GuardrailViolationCode::SPEED_EXCEEDS_CARGO_LIMIT,
                reason,
                "tray",
                -1,
                plan.target_speed_mps,
                speed_info.cruising_max_speed_mps
            });
        }
    }

    // 5. Destination validation (unknown target always rejected; final reachability enforced when requested)
    if (!plan.target_id.empty()) {
        const Vec2& final_wp = plan.waypoints.back();
        if (plan.target_id == map.kitchen.id) {
            if (require_final_target && !map.kitchen.contains(final_wp)) {
                const double d = map.kitchen.distance_to_edge(final_wp);
                result.violations.push_back(GuardrailViolation{
                    GuardrailViolationCode::TARGET_NOT_REACHED,
                    "Zielpunkt (" + fmt2(final_wp.x) + ", " + fmt2(final_wp.y) +
                        ") liegt nicht innerhalb der Küche-Zone (Abstand " + fmt2(d) + " m).",
                    map.kitchen.id,
                    static_cast<int>(plan.waypoints.size() - 1),
                    d,
                    0.0
                });
            }
        } else if (const Table* table = map.find_table(plan.target_id)) {
            if (require_final_target) {
                const double d = table->distance_to_edge(final_wp);
                if (d > constants::TABLE_INTERACT_DIST + kEps) {
                    result.violations.push_back(GuardrailViolation{
                        GuardrailViolationCode::TARGET_NOT_REACHED,
                        "Zielpunkt erreicht " + table->label + " ('" + table->id +
                            "') nicht (Abstand zur Tischkante " + fmt2(d) + " m > " +
                            fmt2(constants::TABLE_INTERACT_DIST) + " m).",
                        table->id,
                        static_cast<int>(plan.waypoints.size() - 1),
                        d,
                        constants::TABLE_INTERACT_DIST
                    });
                }
            }
        } else {
            result.violations.push_back(GuardrailViolation{
                GuardrailViolationCode::INVALID_PLAN_FORMAT,
                "Unbekanntes Ziel '" + plan.target_id + "'.",
                plan.target_id,
                -1,
                0.0,
                0.0
            });
        }
    }

    result.approved = result.violations.empty();
    result.status   = result.approved ? GuardrailStatus::APPROVED : GuardrailStatus::REJECTED;
    return result;
}

// =============================================================================
// Stage 2: Runtime Safety Shield (20 Hz)
// =============================================================================

GuardrailResult Guardrail::evaluate_runtime_shield(
    const WorldPerception& perception,
    const std::optional<ActionPlan>& active_plan,
    std::size_t current_waypoint_idx)
{
    GuardrailResult result;
    result.stage = GuardrailStage::RUNTIME_SHIELD;

    const Vec2 robot_pos = perception.robot.position();

    double      min_person_dist = std::numeric_limits<double>::infinity();
    std::string closest_person_id;

    for (const auto& p : perception.visible_persons) {
        const double d = robot_pos.distance_to(p.position());
        if (d < min_person_dist) {
            min_person_dist   = d;
            closest_person_id = p.id;
        }
    }

    // Check 1: Direct intrusion into the 2.0 m safety circle around the robot
    if (min_person_dist < constants::PERSON_MIN_SAFETY_DIST - kEps) {
        result.approved                = false;
        result.status                  = GuardrailStatus::REJECTED;
        result.runtime_action          = RuntimeShieldAction::EMERGENCY_STOP_REPLAN;
        result.effective_max_speed_mps = 0.0;
        result.limiting_factor         = "PERSON_SAFETY_STOP";
        result.violations.push_back(GuardrailViolation{
            GuardrailViolationCode::PERSON_SAFETY_VIOLATION,
            "Runtime Safety Shield: Sofort-Stopp! Person '" + closest_person_id +
                "' unterschreitet Sicherheitsradius (" + fmt2(min_person_dist) + " m < " +
                fmt2(constants::PERSON_MIN_SAFETY_DIST) + " m). Dynamisches Re-Planning ausgelöst.",
            closest_person_id,
            -1,
            min_person_dist,
            constants::PERSON_MIN_SAFETY_DIST
        });
        return result;
    }

    // Check 2: Visible person blocking the remaining planned path (< 2.0 m to upcoming segments)
    if (active_plan && current_waypoint_idx < active_plan->waypoints.size()) {
        std::vector<Vec2> remaining;
        remaining.reserve(active_plan->waypoints.size() - current_waypoint_idx + 1);
        remaining.push_back(robot_pos);
        for (std::size_t i = current_waypoint_idx; i < active_plan->waypoints.size(); ++i) {
            remaining.push_back(active_plan->waypoints[i]);
        }

        for (const auto& p : perception.visible_persons) {
            const Vec2 p_pos = p.position();
            for (std::size_t seg = 0; seg + 1 < remaining.size(); ++seg) {
                const double seg_d = point_to_segment_distance(p_pos, remaining[seg], remaining[seg + 1]);
                if (seg_d < constants::PERSON_MIN_SAFETY_DIST - kEps) {
                    result.approved                = false;
                    result.status                  = GuardrailStatus::REJECTED;
                    result.runtime_action          = RuntimeShieldAction::EMERGENCY_STOP_REPLAN;
                    result.effective_max_speed_mps = 0.0;
                    result.limiting_factor         = "PERSON_PATH_BLOCKED";
                    result.violations.push_back(GuardrailViolation{
                        GuardrailViolationCode::PERSON_SAFETY_VIOLATION,
                        "Runtime Safety Shield: Sofort-Stopp! Person '" + p.id +
                            "' blockiert den geplanten Pfad auf Segment " + std::to_string(seg) +
                            " (Abstand " + fmt2(seg_d) + " m < " +
                            fmt2(constants::PERSON_MIN_SAFETY_DIST) + " m). Dynamisches Re-Planning ausgelöst.",
                        p.id,
                        static_cast<int>(seg),
                        seg_d,
                        constants::PERSON_MIN_SAFETY_DIST
                    });
                    return result;
                }
            }
        }
    }

    // Check 3: Dynamic speed limit (person < 3.5 m throttling combined with cargo physics)
    const SpeedLimitInfo speed_info = compute_effective_speed_limit(
        perception.memory.tray,
        min_person_dist);

    result.approved                = true;
    result.status                  = GuardrailStatus::APPROVED;
    result.effective_max_speed_mps = speed_info.cruising_max_speed_mps;
    result.limiting_factor         = speed_info.limiting_factor;

    const bool throttle_due_to_person = speed_info.person_slowdown_active;
    const bool throttle_due_to_cargo  =
        active_plan && (active_plan->target_speed_mps > speed_info.cruising_max_speed_mps + kEps);

    if (throttle_due_to_person || throttle_due_to_cargo) {
        result.runtime_action = RuntimeShieldAction::THROTTLE_SPEED;
    } else {
        result.runtime_action = RuntimeShieldAction::CONTINUE;
    }

    return result;
}

} // namespace rs
