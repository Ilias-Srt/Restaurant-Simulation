#pragma once

#include <optional>
#include <string>
#include <vector>

#include "guardrail.hpp"
#include "llm_client.hpp"
#include "mock_agents.hpp"
#include "types.hpp"

namespace rs {

struct SupervisorCallResult {
    bool                    transport_ok = true;
    long long               latency_ms   = 0;
    std::string             transport_error;
    MissionValidationResult validation;
};

struct CargoUpdateResult {
    bool                     updated    = false;
    bool                     used_llm   = false;
    long long                latency_ms = 0;
    std::string              summary;
    std::vector<MissionStep> updated_remaining_steps;
};

struct PlannerCallResult {
    bool                      ok         = false;
    long long                 latency_ms = 0;
    std::string               error;
    std::optional<ActionPlan> plan;
};

// Stateless hierarchical Multi-Agent Pipeline (Supervisor + Planner)
// Dispatches cleanly between MOCK mode and OpenAI-compatible LLMs (Ollama / OpenAI / Gemini).
// All LLM outputs pass through deterministic C++ validation (Scope-Guardrail & parse_planner_json).
class AgentPipeline {
public:
    // --- Supervisor Agent ---

    // Decomposes a free German command into a strictly validated MissionPlan (Anti-Chatbot).
    [[nodiscard]] static SupervisorCallResult run_supervisor_command(
        const LlmConfig& config,
        const std::string& user_command,
        const WorldPerception& perception,
        const std::string& mission_id);

    // Re-evaluates remaining steps after a PICKUP tray-sensor event (e.g. TIME_CRITICAL / SPILL_SENSITIVE).
    [[nodiscard]] static CargoUpdateResult run_supervisor_cargo_update(
        const LlmConfig& config,
        const MissionPlan& current_mission,
        int completed_pickup_index,
        const CargoItem& sensed_item,
        const WorldPerception& perception);

    // --- Planner Agent ---

    // Plans collision-free waypoints + target speed for the active GOTO step.
    // Receives previous_plan & rejection_feedback on retries (attempt 2..3) or Runtime Shield replans.
    [[nodiscard]] static PlannerCallResult run_planner_step(
        const LlmConfig& config,
        const MissionStep& step,
        const WorldPerception& perception,
        int attempt,
        const std::optional<ActionPlan>& previous_plan,
        const std::optional<GuardrailResult>& rejection_feedback,
        bool inject_demo_speed_violation = false);

    // Exposed prompt builders for inspection / testing
    [[nodiscard]] static std::string build_supervisor_system_prompt();
    [[nodiscard]] static std::string build_planner_system_prompt();
    [[nodiscard]] static nlohmann::json build_planner_user_payload(
        const MissionStep& step,
        const WorldPerception& perception,
        int attempt,
        const std::optional<ActionPlan>& previous_plan,
        const std::optional<GuardrailResult>& rejection_feedback);
};

} // namespace rs
