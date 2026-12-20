#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "types.hpp"

namespace rs {

// Breakdown of deterministic speed limits from cargo physics and person proximity.
// Rule: strictest (lowest) active speed limit ALWAYS wins.
struct SpeedLimitInfo {
    double      cargo_max_speed_mps     = constants::MAX_SPEED_STANDARD;
    std::string cargo_limiting_factor   = "STANDARD";
    bool        person_slowdown_active  = false; // visible person < 3.5 m
    bool        person_stop_active      = false; // visible person < 2.0 m
    double      cruising_max_speed_mps  = constants::MAX_SPEED_STANDARD; // min(cargo, person_slowdown ? 0.5 : inf)
    double      effective_max_speed_mps = constants::MAX_SPEED_STANDARD; // 0.0 if person_stop_active
    std::string limiting_factor         = "STANDARD";
    bool        has_time_critical       = false;
    bool        has_fragile_heavy       = false;
    bool        has_spill_sensitive     = false;
};

// Pure deterministic C++ 2-stage Safety & Physics Guardrail (no LLM involved).
class Guardrail {
public:
    // --- Pure 2D Geometry Primitives ---

    // Exact Euclidean distance from point p to line segment [a, b].
    [[nodiscard]] static double point_to_segment_distance(const Vec2& p, const Vec2& a, const Vec2& b);

    // Exact Euclidean distance from line segment [a, b] to axis-aligned rectangle (0.0 if intersecting).
    [[nodiscard]] static double segment_to_rect_distance(const Vec2& a, const Vec2& b, const RectZone& rect);

    // Minimum distance from point p to the 4 outer arena walls (negative if outside arena).
    [[nodiscard]] static double point_to_wall_clearance(const Vec2& p, double world_width, double world_height);

    // --- Deterministic Speed Precedence Logic ---

    // Evaluates cargo physics tags across all tray items combined with closest person distance.
    [[nodiscard]] static SpeedLimitInfo compute_effective_speed_limit(
        const std::vector<CargoItem>& tray,
        double min_person_dist_m);

    // --- Stage 1: Pre-Flight Check ---

    // Validates a Planner ActionPlan against walls, tables, visible persons (>= 1.0 m),
    // combined safety/physics speed limits, and (when require_final_target is true)
    // final destination reachability.
    [[nodiscard]] static GuardrailResult check_pre_flight(
        const ActionPlan& plan,
        const WorldPerception& perception,
        bool require_final_target = false);

    // --- Stage 2: Runtime Safety Shield (20 Hz) ---

    // Monitors live non-omniscient sensor data during motion:
    //   - person < 2.5 m  -> THROTTLE_SPEED (<= 0.5 m/s, or 0.4 m/s if SPILL_SENSITIVE)
    //   - person < 1.0 m or blocking remaining path -> EMERGENCY_STOP_REPLAN (0.0 m/s)
    [[nodiscard]] static GuardrailResult evaluate_runtime_shield(
        const WorldPerception& perception,
        const std::optional<ActionPlan>& active_plan,
        std::size_t current_waypoint_idx);
};

} // namespace rs
