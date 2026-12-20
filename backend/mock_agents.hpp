#pragma once

#include <optional>
#include <string>
#include <vector>

#include "guardrail.hpp"
#include "simulation.hpp"
#include "types.hpp"

namespace rs {

// =============================================================================
// Mock Supervisor & Grid-A* Planner (Phase 3 offline / presentation mode)
// Implements:
//  - Strict Anti-Chatbot Scope-Guardrail (returns raw JSON validated via validate_supervisor_json)
//  - German natural-language parsing for GOTO, PICKUP, DELIVER, SERVICE & dynamic items
//  - Distance-Matrix route optimization (e.g. 1 -> 3 -> 2 instead of 1 -> 2 -> 3)
//  - Post-PICKUP cargo sensor re-evaluation
//  - Collision-free & person-safe 2D Grid-A* path planner with optional deliberate
//    Attempt-1 speed violation for live Guardrail-Reject -> Correction showcase
// =============================================================================
class MockAgentBackend {
public:
    // Produces raw Supervisor JSON conforming to protocol.md (to be validated deterministically).
    [[nodiscard]] static nlohmann::json generate_supervisor_json(
        const std::string& user_command,
        const WorldPerception& perception);

    // Produces raw Supervisor JSON for the scripted thesis presentation demo mission.
    [[nodiscard]] static nlohmann::json generate_demo_supervisor_json(
        const WorldPerception& perception);

    // Re-evaluates remaining mission steps after a PICKUP cargo sensor event.
    // Raises delivery priority to HIGH for TIME_CRITICAL and logs caution for SPILL_SENSITIVE.
    static std::string evaluate_cargo_sensor_event(
        MissionPlan& mission,
        int completed_pickup_index,
        const CargoItem& sensed_item);

    // Computes the next receding-horizon (~1.25 m) collision-free & person-safe waypoint(s)
    // toward step.target_id using local 2D Grid A* (only uses non-omniscient visible_persons).
    [[nodiscard]] static std::vector<Vec2> compute_local_horizon_waypoints(
        const MissionStep& step,
        const WorldPerception& perception,
        double horizon_m = constants::LOCAL_PLAN_HORIZON_M,
        int attempt = 1);

    // Plans a receding-horizon (~1.25 m) waypoint trajectory + target speed using 2D Grid A*.
    // When inject_demo_speed_violation is true and attempt == 1 with SPILL_SENSITIVE cargo,
    // intentionally proposes 1.40 m/s to showcase Pre-Flight Guardrail rejection & Attempt-2 fix.
    [[nodiscard]] static std::optional<ActionPlan> plan_action(
        const MissionStep& step,
        const WorldPerception& perception,
        int attempt,
        const std::optional<GuardrailResult>& rejection_feedback,
        bool inject_demo_speed_violation = false);
};

} // namespace rs
