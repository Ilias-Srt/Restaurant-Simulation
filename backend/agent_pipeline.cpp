#include "agent_pipeline.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <sstream>

namespace rs {

namespace {

nlohmann::json build_candidate_stop_points(const StaticMap& map, const std::string& target_id) {
    nlohmann::json arr = nlohmann::json::array();
    if (target_id == map.kitchen.id) {
        arr.push_back({{"x", 2.4}, {"y", 6.0}});
        arr.push_back({{"x", 3.2}, {"y", 6.0}});
        return arr;
    }
    const Table* t = map.find_table(target_id);
    if (!t) return arr;

    constexpr double kStand = 0.70;
    const std::array<Vec2, 4> pts = {
        Vec2{t->min_x() - kStand, t->y},
        Vec2{t->max_x() + kStand, t->y},
        Vec2{t->x, t->min_y() - kStand},
        Vec2{t->x, t->max_y() + kStand}
    };
    for (const auto& p : pts) {
        if (Guardrail::point_to_wall_clearance(p, map.world_width, map.world_height) >= constants::ROBOT_RADIUS + 0.1) {
            arr.push_back({{"x", p.x}, {"y", p.y}});
        }
    }
    return arr;
}

} // namespace

// =============================================================================
// System Prompts (compact, strict JSON, reliable for local 3B & Cloud LLMs)
// =============================================================================

std::string AgentPipeline::build_supervisor_system_prompt() {
    return R"(You are the Supervisor Agent of a restaurant service robot. Output ONLY ONE valid JSON object, NO prose, NO chat.

ANTI-CHATBOT SCOPE GUARDRAIL:
- NEVER answer math, trivia, weather, or chat.
- Off-topic (e.g. "Was ist 10 mal 10?"): {"status":"UNPLANNABLE","error_code":"OFF_TOPIC","steps":[]}
- Unintelligible: {"status":"UNPLANNABLE","error_code":"UNINTELLIGIBLE","steps":[]}
- Invalid location (outside kitchen, table_1..table_6): {"status":"UNPLANNABLE","error_code":"INVALID_TARGET","steps":[]}

VALID ENUMS:
- target_id: "kitchen", "table_1", "table_2", "table_3", "table_4", "table_5", "table_6".
- action: "GOTO", "PICKUP", "DELIVER", "SERVICE". Always emit "GOTO" before PICKUP/DELIVER/SERVICE at another location.
- priority: "HIGH" ("sofort/eilig/dringend"), "NORMAL", "LOW" ("irgendwann/zwischendurch/später").
- inferred_physics_tags (required on PICKUP): array from ["STANDARD","TIME_CRITICAL","SPILL_SENSITIVE","FRAGILE_HEAVY"].
  Examples: "Heiße Suppe"/"Eiskaffee"->["TIME_CRITICAL","SPILL_SENSITIVE"]; "Steak"/"Eisbecher"/"Pizza"->["TIME_CRITICAL"]; "Gläser"/"Wasser"->["SPILL_SENSITIVE"]; "Geschirr"/"Tellerstapel"->["FRAGILE_HEAVY"].
- On PICKUP/DELIVER set exact German "item_name" from prompt. On SERVICE set short German "service_description" and "dwell_time_s":2.0.

MANDATORY ROUTE OPTIMIZATION (ALWAYS APPLY!):
- First order by priority (HIGH before NORMAL before LOW) and true physical dependencies (PICKUP before DELIVER of the same item).
- Within the SAME priority, NEVER blindly keep the user's mention order! Conversational connectors like "und", "danach", "noch", "außerdem" between independent table tasks do NOT forbid reordering!
- ALWAYS calculate and compare total travel distance using `perception.distance_matrix` (`from_robot` + `between_locations`) and pick the STRICTLY SHORTEST route!
  Example 1: Robot at kitchen, independent SERVICE at table_2 and table_3 (both NORMAL):
    kitchen->table_3->table_2 = 4.70 + 6.80 = 11.50m  vs  kitchen->table_2->table_3 = 10.95 + 6.80 = 17.75m
    -> table_3 is ON THE WAY to table_2, so you MUST visit table_3 FIRST, then table_2!
  Example 2: After table_1, tasks at table_2 and table_3:
    table_1->table_3->table_2 = 4.00 + 6.80 = 10.80m  vs  table_1->table_2->table_3 = 5.50 + 6.80 = 12.30m
    -> MUST visit table_3 FIRST, then table_2!
- On trigger=="CARGO_SENSOR_UPDATE": update `remaining_steps` (raise delivery to HIGH if TIME_CRITICAL) and return same schema.

EXAMPLE PLANNABLE OUTPUT:
{"status":"PLANNABLE","error_code":"NONE","steps":[{"action":"GOTO","target_id":"kitchen","priority":"HIGH"},{"action":"PICKUP","target_id":"kitchen","priority":"HIGH","item_name":"Steak","inferred_physics_tags":["TIME_CRITICAL"]},{"action":"GOTO","target_id":"table_4","priority":"HIGH"},{"action":"DELIVER","target_id":"table_4","priority":"HIGH","item_name":"Steak"}]})";
}

std::string AgentPipeline::build_planner_system_prompt() {
    return R"(2D robot local-step planner (~1.25m receding horizon in 16x12m restaurant).
Output ONLY compact single-line JSON (NO newlines, NO prose):
{"waypoints":[{"x":3.2,"y":6.0}],"target_speed_mps":1.2}
Rules:
1. Plan ONLY the next ~1.25m step toward `goal` using `next_step_hint` (do NOT plan the whole room at once).
2. Keep >=0.45m from tables/walls and >=1.05m from all `visible_persons`.
3. `target_speed_mps` MUST be > 0.0 and <= `max_speed` (strictest wins: SPILL_SENSITIVE 0.4, person<2.5m 0.5, FRAGILE_HEAVY 0.6, STANDARD 1.2, TIME_CRITICAL 1.5). NEVER output 0.0!
4. If `rejection_feedback` is not null, fix every violation and keep 0.0 < target_speed_mps <= `max_speed`.)";
}

nlohmann::json AgentPipeline::build_planner_user_payload(
    const MissionStep& step,
    const WorldPerception& perception,
    int attempt,
    const std::optional<ActionPlan>& previous_plan,
    const std::optional<GuardrailResult>& rejection_feedback)
{
    auto r2 = [](double v) { return std::round(v * 100.0) / 100.0; };

    // Compute compact local ~1.25 m receding-horizon guidance waypoints (non-omniscient: visible_persons only)
    const std::vector<Vec2> hint_wps = MockAgentBackend::compute_local_horizon_waypoints(
        step, perception, constants::LOCAL_PLAN_HORIZON_M, attempt);

    const Vec2 robot_pos = perception.robot.position();

    // Compute exact minimum person distance across BOTH robot position AND along hint_wps
    // so `max_speed` matches Stage 1 Pre-Flight Guardrail on Attempt 1 (eliminates needless retries!)
    double min_person_dist = std::numeric_limits<double>::infinity();
    nlohmann::json vis_persons = nlohmann::json::array();
    for (const auto& p : perception.visible_persons) {
        const Vec2 p_pos = p.position();
        min_person_dist  = std::min(min_person_dist, robot_pos.distance_to(p_pos));
        Vec2 prev        = robot_pos;
        for (const auto& wp : hint_wps) {
            min_person_dist = std::min(min_person_dist, Guardrail::point_to_segment_distance(p_pos, prev, wp));
            prev            = wp;
        }
        vis_persons.push_back({
            {"id", p.id},
            {"x", r2(p.x)},
            {"y", r2(p.y)},
            {"dist", r2(p.distance_to_robot)}
        });
    }

    nlohmann::json tray_tags = nlohmann::json::array();
    for (const auto& item : perception.memory.tray) {
        for (const auto tag : item.physics_tags) {
            const auto s = std::string(to_string(tag));
            if (std::find(tray_tags.begin(), tray_tags.end(), s) == tray_tags.end()) {
                tray_tags.push_back(s);
            }
        }
    }

    // Use positive cruising_max_speed_mps (never 0.0!) so Planner can safely escape after a Runtime Shield E-stop
    const SpeedLimitInfo speed_info = Guardrail::compute_effective_speed_limit(
        perception.memory.tray, min_person_dist);
    double max_speed = speed_info.cruising_max_speed_mps;

    nlohmann::json feedback_json = nullptr;
    if (rejection_feedback) {
        GuardrailResult sanitized = *rejection_feedback;
        if (sanitized.effective_max_speed_mps > 0.0) {
            max_speed = std::min(max_speed, sanitized.effective_max_speed_mps);
        } else {
            // Runtime Shield reports 0.0 for the stop itself; give Planner the safe positive escape speed!
            sanitized.effective_max_speed_mps = max_speed;
        }
        feedback_json = sanitized;
    }

    nlohmann::json payload = {
        {"pos", {r2(perception.robot.x), r2(perception.robot.y)}},
        {"goal", step.target_id},
        {"horizon_m", constants::LOCAL_PLAN_HORIZON_M},
        {"next_step_hint", hint_wps},
        {"visible_persons", vis_persons},
        {"tray_tags", tray_tags},
        {"max_speed", r2(max_speed)},
        {"attempt", attempt},
        {"previous_plan", previous_plan ? nlohmann::json(*previous_plan) : nlohmann::json(nullptr)},
        {"rejection_feedback", feedback_json}
    };

    if (hint_wps.empty()) {
        payload["candidate_stop_points"] = build_candidate_stop_points(perception.static_map, step.target_id);
    }
    return payload;
}

// =============================================================================
// Supervisor Execution
// =============================================================================

SupervisorCallResult AgentPipeline::run_supervisor_command(
    const LlmConfig& config,
    const std::string& user_command,
    const WorldPerception& perception,
    const std::string& mission_id)
{
    SupervisorCallResult out;

    if (config.mode == LlmMode::MOCK) {
        const nlohmann::json raw = MockAgentBackend::generate_supervisor_json(user_command, perception);
        out.transport_ok = true;
        out.validation   = validate_supervisor_json(raw, perception.static_map, user_command, mission_id, 1);
        return out;
    }

    // Build pre-sorted nearest locations list so Supervisor immediately spots on-the-way targets
    std::vector<std::pair<double, std::string>> sorted_locs;
    for (const auto& [loc_id, dist_m] : perception.distance_matrix.from_robot) {
        sorted_locs.emplace_back(dist_m, loc_id);
    }
    std::sort(sorted_locs.begin(), sorted_locs.end());
    nlohmann::json nearest_json = nlohmann::json::array();
    for (const auto& [dist_m, loc_id] : sorted_locs) {
        nearest_json.push_back({{"id", loc_id}, {"dist_m", dist_m}});
    }

    // Stateless JSON context per protocol.md Section 4.1
    const nlohmann::json user_payload = {
        {"trigger", "NEW_USER_COMMAND"},
        {"user_command", user_command},
        {"perception", {
            {"robot", {{"x", perception.robot.x}, {"y", perception.robot.y}, {"status", perception.robot.status}}},
            {"memory", perception.memory},
            {"nearest_locations_from_robot", nearest_json},
            {"distance_matrix", perception.distance_matrix}
        }},
        {"remaining_steps", nlohmann::json::array()},
        {"sensor_event", nullptr}
    };

    const LlmChatResult llm = LlmClient::chat_completion_json(
        config,
        build_supervisor_system_prompt(),
        user_payload.dump(),
        512,
        false);

    out.latency_ms = llm.latency_ms;
    if (!llm.ok) {
        // Distinguish network/HTTP failure from unparseable LLM JSON (both safely rejected!)
        if (llm.http_status == 0 || llm.http_status >= 400) {
            out.transport_ok    = false;
            out.transport_error = llm.error;
        }
        out.validation = MissionValidationResult{
            false,
            MissionErrorCode::UNINTELLIGIBLE,
            hardcoded_rejection_message(MissionErrorCode::UNINTELLIGIBLE),
            std::nullopt
        };
        return out;
    }

    // Deterministic C++ Scope-Guardrail validation (Anti-Chatbot!)
    out.transport_ok = true;
    out.validation   = validate_supervisor_json(
        llm.parsed_json,
        perception.static_map,
        user_command,
        mission_id,
        1);
    return out;
}

CargoUpdateResult AgentPipeline::run_supervisor_cargo_update(
    const LlmConfig& config,
    const MissionPlan& current_mission,
    int completed_pickup_index,
    const CargoItem& sensed_item,
    const WorldPerception& perception)
{
    CargoUpdateResult out;

    // Collect remaining PENDING steps after completed_pickup_index
    std::vector<MissionStep> remaining;
    for (int i = completed_pickup_index + 1; i < static_cast<int>(current_mission.steps.size()); ++i) {
        if (current_mission.steps[static_cast<std::size_t>(i)].state == StepState::PENDING) {
            remaining.push_back(current_mission.steps[static_cast<std::size_t>(i)]);
        }
    }
    if (remaining.empty()) {
        out.summary = "Keine verbleibenden Schritte nach PICKUP.";
        return out;
    }

    if (config.mode == LlmMode::MOCK) {
        MissionPlan copy = current_mission;
        out.summary = MockAgentBackend::evaluate_cargo_sensor_event(copy, completed_pickup_index, sensed_item);
        out.updated = true;
        out.updated_remaining_steps.assign(
            copy.steps.begin() + completed_pickup_index + 1,
            copy.steps.end());
        return out;
    }

    const nlohmann::json user_payload = {
        {"trigger", "CARGO_SENSOR_UPDATE"},
        {"user_command", current_mission.original_command},
        {"perception", {
            {"robot", {{"x", perception.robot.x}, {"y", perception.robot.y}}},
            {"memory", perception.memory},
            {"distance_matrix", perception.distance_matrix},
            {"effective_max_speed_mps", perception.effective_max_speed_mps},
            {"speed_limiting_factor", perception.speed_limiting_factor}
        }},
        {"remaining_steps", remaining},
        {"sensor_event", sensed_item}
    };

    const LlmChatResult llm = LlmClient::chat_completion_json(
        config,
        build_supervisor_system_prompt(),
        user_payload.dump());
    out.latency_ms = llm.latency_ms;

    if (llm.ok) {
        const auto val = validate_supervisor_json(
            llm.parsed_json,
            perception.static_map,
            current_mission.original_command,
            current_mission.mission_id,
            current_mission.revision + 1);

        // Sanity guard: ensure LLM didn't drop all pending steps
        if (val.valid && val.plan && !val.plan->steps.empty()) {
            out.updated                 = true;
            out.used_llm                = true;
            out.updated_remaining_steps = val.plan->steps;
            out.summary = "Supervisor-LLM hat verbleibende " +
                          std::to_string(out.updated_remaining_steps.size()) +
                          " Schritte nach Sensor-Event ('" + sensed_item.name + "') neu bewertet (" +
                          std::to_string(llm.latency_ms) + " ms).";
            return out;
        }
    }

    // Safe deterministic fallback if LLM returned invalid JSON on cargo re-evaluation
    MissionPlan copy = current_mission;
    out.summary = MockAgentBackend::evaluate_cargo_sensor_event(copy, completed_pickup_index, sensed_item) +
                  " (Fallback nach ungültiger LLM-Antwort).";
    out.updated = true;
    out.updated_remaining_steps.assign(
        copy.steps.begin() + completed_pickup_index + 1,
        copy.steps.end());
    return out;
}

// =============================================================================
// Planner Execution
// =============================================================================

PlannerCallResult AgentPipeline::run_planner_step(
    const LlmConfig& config,
    const MissionStep& step,
    const WorldPerception& perception,
    int attempt,
    const std::optional<ActionPlan>& previous_plan,
    const std::optional<GuardrailResult>& rejection_feedback,
    bool inject_demo_speed_violation)
{
    PlannerCallResult out;

    if (config.mode == LlmMode::MOCK) {
        auto plan = MockAgentBackend::plan_action(
            step, perception, attempt, rejection_feedback, inject_demo_speed_violation);
        if (!plan) {
            out.ok    = false;
            out.error = "Mock-A*-Planer fand keinen freien Pfad bei aktueller Personenlage.";
            return out;
        }
        out.ok   = true;
        out.plan = std::move(plan);
        return out;
    }

    const nlohmann::json user_payload = build_planner_user_payload(
        step, perception, attempt, previous_plan, rejection_feedback);

    const LlmChatResult llm = LlmClient::chat_completion_json(
        config,
        build_planner_system_prompt(),
        user_payload.dump(),
        128,
        true);

    out.latency_ms = llm.latency_ms;
    if (!llm.ok) {
        out.ok    = false;
        out.error = llm.error;
        return out;
    }

    auto parsed = parse_planner_json(llm.parsed_json, step.step_id, attempt, step.target_id);
    if (!parsed) {
        out.ok    = false;
        out.error = "Planungs-LLM lieferte kein gültiges ActionPlan-JSON (waypoints + target_speed_mps).";
        return out;
    }

    out.ok   = true;
    out.plan = std::move(parsed);
    return out;
}

} // namespace rs
