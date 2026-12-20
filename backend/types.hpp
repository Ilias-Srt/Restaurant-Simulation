#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

// Guard against Win32 <wingdi.h> defining `#define ERROR 0` when <httplib.h> is included first
#ifdef ERROR
#undef ERROR
#endif

namespace rs {

// =============================================================================
// 1. Simulation, Geometry, Safety & Physics Constants
// =============================================================================
namespace constants {

inline constexpr double SIM_HZ = 20.0;
inline constexpr double SIM_DT = 1.0 / SIM_HZ;

inline constexpr double WORLD_WIDTH  = 16.0; // meters (X axis)
inline constexpr double WORLD_HEIGHT = 12.0; // meters (Y axis)

inline constexpr double ROBOT_RADIUS  = 0.35; // meters
inline constexpr double PERSON_RADIUS = 0.35; // meters

// Non-omniscient local perception radius for detecting moving persons
inline constexpr double SENSOR_RADIUS = 5.5; // meters

// Interaction thresholds
inline constexpr double TABLE_INTERACT_DIST = 1.0;  // robot center <= 1.0 m from table edge
inline constexpr double STOPPED_SPEED_EPS   = 0.05; // m/s threshold to count as halted

// Deterministic safety radii around detected persons
inline constexpr double PERSON_MIN_SAFETY_DIST = 1.0; // hard minimum clearance / E-stop
inline constexpr double PERSON_SLOWDOWN_DIST   = 2.5; // triggers 0.5 m/s slowdown

// Receding-horizon local step distance (~1 m lookahead per planning cycle)
inline constexpr double LOCAL_PLAN_HORIZON_M   = 1.25;

// Deterministic speed limits (strictest / lowest active limit ALWAYS wins)
inline constexpr double MAX_SPEED_TIME_CRITICAL   = 1.5; // only if no delicate tags & no nearby person
inline constexpr double MAX_SPEED_STANDARD        = 1.2; // empty tray or STANDARD cargo
inline constexpr double MAX_SPEED_FRAGILE_HEAVY   = 0.6; // stacked plates / fragile / heavy
inline constexpr double MAX_SPEED_NEAR_PERSON     = 0.5; // person within 2.5 m (overrides urgency)
inline constexpr double MAX_SPEED_SPILL_SENSITIVE = 0.4; // liquid / spill-sensitive (strictest)

// Execution & planning defaults
inline constexpr double DEFAULT_SERVICE_DWELL_S = 2.0;
inline constexpr int    MAX_PLANNING_RETRIES    = 3;
inline constexpr int    DEFAULT_SERVER_PORT     = 8080;

// Maximum length for structured labels (prevents LLM chat leakage into fields)
inline constexpr std::size_t MAX_ITEM_NAME_LEN           = 64;
inline constexpr std::size_t MAX_SERVICE_DESCRIPTION_LEN = 80;

} // namespace constants

// =============================================================================
// 2. Strict Enum Conversion Helpers
// =============================================================================
namespace detail {

template <typename Enum>
[[noreturn]] inline void throw_invalid_enum(std::string_view type_name, const nlohmann::json& j) {
    throw nlohmann::json::type_error::create(
        302,
        std::string("Invalid enum value for ") + std::string(type_name) + ": " + j.dump(),
        &j);
}

inline bool is_finite_number(const nlohmann::json& j) {
    return j.is_number() && std::isfinite(j.get<double>());
}

inline std::string trim_copy(std::string_view sv) {
    std::size_t start = 0;
    while (start < sv.size() && (sv[start] == ' ' || sv[start] == '\t' || sv[start] == '\n' || sv[start] == '\r')) {
        ++start;
    }
    std::size_t end = sv.size();
    while (end > start && (sv[end - 1] == ' ' || sv[end - 1] == '\t' || sv[end - 1] == '\n' || sv[end - 1] == '\r')) {
        --end;
    }
    return std::string(sv.substr(start, end - start));
}

} // namespace detail

// =============================================================================
// 3. Domain Enums (1:1 with protocol.md)
// =============================================================================

enum class PhysicsTag {
    STANDARD,
    TIME_CRITICAL,
    SPILL_SENSITIVE,
    FRAGILE_HEAVY
};

inline std::string_view to_string(PhysicsTag v) {
    switch (v) {
        case PhysicsTag::STANDARD:        return "STANDARD";
        case PhysicsTag::TIME_CRITICAL:   return "TIME_CRITICAL";
        case PhysicsTag::SPILL_SENSITIVE: return "SPILL_SENSITIVE";
        case PhysicsTag::FRAGILE_HEAVY:   return "FRAGILE_HEAVY";
    }
    return "STANDARD";
}

inline std::optional<PhysicsTag> parse_physics_tag(std::string_view s) {
    if (s == "STANDARD")        return PhysicsTag::STANDARD;
    if (s == "TIME_CRITICAL")   return PhysicsTag::TIME_CRITICAL;
    if (s == "SPILL_SENSITIVE") return PhysicsTag::SPILL_SENSITIVE;
    if (s == "FRAGILE_HEAVY")   return PhysicsTag::FRAGILE_HEAVY;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, PhysicsTag v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, PhysicsTag& v) {
    if (!j.is_string()) detail::throw_invalid_enum<PhysicsTag>("PhysicsTag", j);
    auto parsed = parse_physics_tag(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<PhysicsTag>("PhysicsTag", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class CargoSource {
    PREPLACED_SENSOR,
    SUPERVISOR_DYNAMIC
};

inline std::string_view to_string(CargoSource v) {
    switch (v) {
        case CargoSource::PREPLACED_SENSOR:   return "PREPLACED_SENSOR";
        case CargoSource::SUPERVISOR_DYNAMIC: return "SUPERVISOR_DYNAMIC";
    }
    return "PREPLACED_SENSOR";
}

inline std::optional<CargoSource> parse_cargo_source(std::string_view s) {
    if (s == "PREPLACED_SENSOR")   return CargoSource::PREPLACED_SENSOR;
    if (s == "SUPERVISOR_DYNAMIC") return CargoSource::SUPERVISOR_DYNAMIC;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, CargoSource v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, CargoSource& v) {
    if (!j.is_string()) detail::throw_invalid_enum<CargoSource>("CargoSource", j);
    auto parsed = parse_cargo_source(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<CargoSource>("CargoSource", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class RobotStatus {
    IDLE,
    PLANNING,
    MOVING,
    SERVICING,
    STOPPED_BY_SHIELD,
    ERROR
};

inline std::string_view to_string(RobotStatus v) {
    switch (v) {
        case RobotStatus::IDLE:              return "IDLE";
        case RobotStatus::PLANNING:          return "PLANNING";
        case RobotStatus::MOVING:            return "MOVING";
        case RobotStatus::SERVICING:         return "SERVICING";
        case RobotStatus::STOPPED_BY_SHIELD: return "STOPPED_BY_SHIELD";
        case RobotStatus::ERROR:             return "ERROR";
    }
    return "IDLE";
}

inline std::optional<RobotStatus> parse_robot_status(std::string_view s) {
    if (s == "IDLE")              return RobotStatus::IDLE;
    if (s == "PLANNING")          return RobotStatus::PLANNING;
    if (s == "MOVING")            return RobotStatus::MOVING;
    if (s == "SERVICING")         return RobotStatus::SERVICING;
    if (s == "STOPPED_BY_SHIELD") return RobotStatus::STOPPED_BY_SHIELD;
    if (s == "ERROR")             return RobotStatus::ERROR;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, RobotStatus v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, RobotStatus& v) {
    if (!j.is_string()) detail::throw_invalid_enum<RobotStatus>("RobotStatus", j);
    auto parsed = parse_robot_status(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<RobotStatus>("RobotStatus", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class MissionActionType {
    GOTO,
    PICKUP,
    DELIVER,
    SERVICE
};

inline std::string_view to_string(MissionActionType v) {
    switch (v) {
        case MissionActionType::GOTO:    return "GOTO";
        case MissionActionType::PICKUP:  return "PICKUP";
        case MissionActionType::DELIVER: return "DELIVER";
        case MissionActionType::SERVICE: return "SERVICE";
    }
    return "GOTO";
}

inline std::optional<MissionActionType> parse_mission_action_type(std::string_view s) {
    if (s == "GOTO")    return MissionActionType::GOTO;
    if (s == "PICKUP")  return MissionActionType::PICKUP;
    if (s == "DELIVER") return MissionActionType::DELIVER;
    if (s == "SERVICE") return MissionActionType::SERVICE;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, MissionActionType v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, MissionActionType& v) {
    if (!j.is_string()) detail::throw_invalid_enum<MissionActionType>("MissionActionType", j);
    auto parsed = parse_mission_action_type(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<MissionActionType>("MissionActionType", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class Priority {
    HIGH,
    NORMAL,
    LOW
};

inline std::string_view to_string(Priority v) {
    switch (v) {
        case Priority::HIGH:   return "HIGH";
        case Priority::NORMAL: return "NORMAL";
        case Priority::LOW:    return "LOW";
    }
    return "NORMAL";
}

inline std::optional<Priority> parse_priority(std::string_view s) {
    if (s == "HIGH")   return Priority::HIGH;
    if (s == "NORMAL") return Priority::NORMAL;
    if (s == "LOW")    return Priority::LOW;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, Priority v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, Priority& v) {
    if (!j.is_string()) detail::throw_invalid_enum<Priority>("Priority", j);
    auto parsed = parse_priority(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<Priority>("Priority", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class StepState {
    PENDING,
    IN_PROGRESS,
    COMPLETED,
    FAILED,
    CANCELLED
};

inline std::string_view to_string(StepState v) {
    switch (v) {
        case StepState::PENDING:     return "PENDING";
        case StepState::IN_PROGRESS: return "IN_PROGRESS";
        case StepState::COMPLETED:   return "COMPLETED";
        case StepState::FAILED:      return "FAILED";
        case StepState::CANCELLED:   return "CANCELLED";
    }
    return "PENDING";
}

inline std::optional<StepState> parse_step_state(std::string_view s) {
    if (s == "PENDING")     return StepState::PENDING;
    if (s == "IN_PROGRESS") return StepState::IN_PROGRESS;
    if (s == "COMPLETED")   return StepState::COMPLETED;
    if (s == "FAILED")      return StepState::FAILED;
    if (s == "CANCELLED")   return StepState::CANCELLED;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, StepState v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, StepState& v) {
    if (!j.is_string()) detail::throw_invalid_enum<StepState>("StepState", j);
    auto parsed = parse_step_state(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<StepState>("StepState", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class MissionPlanStatus {
    PLANNABLE,
    UNPLANNABLE
};

inline std::string_view to_string(MissionPlanStatus v) {
    switch (v) {
        case MissionPlanStatus::PLANNABLE:   return "PLANNABLE";
        case MissionPlanStatus::UNPLANNABLE: return "UNPLANNABLE";
    }
    return "UNPLANNABLE";
}

inline std::optional<MissionPlanStatus> parse_mission_plan_status(std::string_view s) {
    if (s == "PLANNABLE")   return MissionPlanStatus::PLANNABLE;
    if (s == "UNPLANNABLE") return MissionPlanStatus::UNPLANNABLE;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, MissionPlanStatus v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, MissionPlanStatus& v) {
    if (!j.is_string()) detail::throw_invalid_enum<MissionPlanStatus>("MissionPlanStatus", j);
    auto parsed = parse_mission_plan_status(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<MissionPlanStatus>("MissionPlanStatus", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class MissionErrorCode {
    NONE,
    OFF_TOPIC,
    UNINTELLIGIBLE,
    INVALID_TARGET
};

inline std::string_view to_string(MissionErrorCode v) {
    switch (v) {
        case MissionErrorCode::NONE:           return "NONE";
        case MissionErrorCode::OFF_TOPIC:      return "OFF_TOPIC";
        case MissionErrorCode::UNINTELLIGIBLE: return "UNINTELLIGIBLE";
        case MissionErrorCode::INVALID_TARGET: return "INVALID_TARGET";
    }
    return "UNINTELLIGIBLE";
}

inline std::optional<MissionErrorCode> parse_mission_error_code(std::string_view s) {
    if (s == "NONE")           return MissionErrorCode::NONE;
    if (s == "OFF_TOPIC")      return MissionErrorCode::OFF_TOPIC;
    if (s == "UNINTELLIGIBLE") return MissionErrorCode::UNINTELLIGIBLE;
    if (s == "INVALID_TARGET") return MissionErrorCode::INVALID_TARGET;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, MissionErrorCode v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, MissionErrorCode& v) {
    if (!j.is_string()) detail::throw_invalid_enum<MissionErrorCode>("MissionErrorCode", j);
    auto parsed = parse_mission_error_code(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<MissionErrorCode>("MissionErrorCode", j);
    v = *parsed;
}

// Deterministic, hardcoded UI messages for Scope-Guardrail rejections (Anti-Chatbot)
inline std::string hardcoded_rejection_message(MissionErrorCode code) {
    switch (code) {
        case MissionErrorCode::OFF_TOPIC:
            return "Auftrag abgelehnt (Off-Topic): Bitte einen gültigen Service-Auftrag für das Restaurant eingeben (Küche oder Tisch 1–6).";
        case MissionErrorCode::INVALID_TARGET:
            return "Auftrag abgelehnt (Ungültiges Ziel): Nur die Küche sowie Tisch 1 bis Tisch 6 sind gültige Ziele.";
        case MissionErrorCode::UNINTELLIGIBLE:
        case MissionErrorCode::NONE:
            return "Auftrag nicht verständlich oder nicht planbar – bitte einen gültigen Roboter-Auftrag eingeben.";
    }
    return "Auftrag nicht verständlich oder nicht planbar – bitte einen gültigen Roboter-Auftrag eingeben.";
}

// -----------------------------------------------------------------------------

enum class MemoryOutcome {
    COMPLETED,
    ABORTED,
    REPLANNED
};

inline std::string_view to_string(MemoryOutcome v) {
    switch (v) {
        case MemoryOutcome::COMPLETED: return "COMPLETED";
        case MemoryOutcome::ABORTED:   return "ABORTED";
        case MemoryOutcome::REPLANNED: return "REPLANNED";
    }
    return "COMPLETED";
}

inline std::optional<MemoryOutcome> parse_memory_outcome(std::string_view s) {
    if (s == "COMPLETED") return MemoryOutcome::COMPLETED;
    if (s == "ABORTED")   return MemoryOutcome::ABORTED;
    if (s == "REPLANNED") return MemoryOutcome::REPLANNED;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, MemoryOutcome v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, MemoryOutcome& v) {
    if (!j.is_string()) detail::throw_invalid_enum<MemoryOutcome>("MemoryOutcome", j);
    auto parsed = parse_memory_outcome(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<MemoryOutcome>("MemoryOutcome", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class ActionPlanStatus {
    PROPOSED,
    APPROVED,
    REJECTED,
    EXECUTING,
    COMPLETED,
    ABORTED
};

inline std::string_view to_string(ActionPlanStatus v) {
    switch (v) {
        case ActionPlanStatus::PROPOSED:  return "PROPOSED";
        case ActionPlanStatus::APPROVED:  return "APPROVED";
        case ActionPlanStatus::REJECTED:  return "REJECTED";
        case ActionPlanStatus::EXECUTING: return "EXECUTING";
        case ActionPlanStatus::COMPLETED: return "COMPLETED";
        case ActionPlanStatus::ABORTED:   return "ABORTED";
    }
    return "PROPOSED";
}

inline std::optional<ActionPlanStatus> parse_action_plan_status(std::string_view s) {
    if (s == "PROPOSED")  return ActionPlanStatus::PROPOSED;
    if (s == "APPROVED")  return ActionPlanStatus::APPROVED;
    if (s == "REJECTED")  return ActionPlanStatus::REJECTED;
    if (s == "EXECUTING") return ActionPlanStatus::EXECUTING;
    if (s == "COMPLETED") return ActionPlanStatus::COMPLETED;
    if (s == "ABORTED")   return ActionPlanStatus::ABORTED;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, ActionPlanStatus v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, ActionPlanStatus& v) {
    if (!j.is_string()) detail::throw_invalid_enum<ActionPlanStatus>("ActionPlanStatus", j);
    auto parsed = parse_action_plan_status(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<ActionPlanStatus>("ActionPlanStatus", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class GuardrailStage {
    PRE_FLIGHT,
    RUNTIME_SHIELD
};

inline std::string_view to_string(GuardrailStage v) {
    switch (v) {
        case GuardrailStage::PRE_FLIGHT:     return "PRE_FLIGHT";
        case GuardrailStage::RUNTIME_SHIELD: return "RUNTIME_SHIELD";
    }
    return "PRE_FLIGHT";
}

inline std::optional<GuardrailStage> parse_guardrail_stage(std::string_view s) {
    if (s == "PRE_FLIGHT")     return GuardrailStage::PRE_FLIGHT;
    if (s == "RUNTIME_SHIELD") return GuardrailStage::RUNTIME_SHIELD;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, GuardrailStage v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, GuardrailStage& v) {
    if (!j.is_string()) detail::throw_invalid_enum<GuardrailStage>("GuardrailStage", j);
    auto parsed = parse_guardrail_stage(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<GuardrailStage>("GuardrailStage", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class GuardrailStatus {
    APPROVED,
    REJECTED
};

inline std::string_view to_string(GuardrailStatus v) {
    switch (v) {
        case GuardrailStatus::APPROVED: return "APPROVED";
        case GuardrailStatus::REJECTED: return "REJECTED";
    }
    return "REJECTED";
}

inline std::optional<GuardrailStatus> parse_guardrail_status(std::string_view s) {
    if (s == "APPROVED") return GuardrailStatus::APPROVED;
    if (s == "REJECTED") return GuardrailStatus::REJECTED;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, GuardrailStatus v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, GuardrailStatus& v) {
    if (!j.is_string()) detail::throw_invalid_enum<GuardrailStatus>("GuardrailStatus", j);
    auto parsed = parse_guardrail_status(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<GuardrailStatus>("GuardrailStatus", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class RuntimeShieldAction {
    CONTINUE,
    THROTTLE_SPEED,
    EMERGENCY_STOP_REPLAN
};

inline std::string_view to_string(RuntimeShieldAction v) {
    switch (v) {
        case RuntimeShieldAction::CONTINUE:              return "CONTINUE";
        case RuntimeShieldAction::THROTTLE_SPEED:        return "THROTTLE_SPEED";
        case RuntimeShieldAction::EMERGENCY_STOP_REPLAN: return "EMERGENCY_STOP_REPLAN";
    }
    return "CONTINUE";
}

inline std::optional<RuntimeShieldAction> parse_runtime_shield_action(std::string_view s) {
    if (s == "CONTINUE")              return RuntimeShieldAction::CONTINUE;
    if (s == "THROTTLE_SPEED")        return RuntimeShieldAction::THROTTLE_SPEED;
    if (s == "EMERGENCY_STOP_REPLAN") return RuntimeShieldAction::EMERGENCY_STOP_REPLAN;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, RuntimeShieldAction v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, RuntimeShieldAction& v) {
    if (!j.is_string()) detail::throw_invalid_enum<RuntimeShieldAction>("RuntimeShieldAction", j);
    auto parsed = parse_runtime_shield_action(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<RuntimeShieldAction>("RuntimeShieldAction", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class GuardrailViolationCode {
    WALL_COLLISION,
    TABLE_COLLISION,
    PERSON_SAFETY_VIOLATION,
    SPEED_EXCEEDS_CARGO_LIMIT,
    SPEED_EXCEEDS_PERSON_LIMIT,
    INVALID_PLAN_FORMAT,
    TARGET_NOT_REACHED
};

inline std::string_view to_string(GuardrailViolationCode v) {
    switch (v) {
        case GuardrailViolationCode::WALL_COLLISION:             return "WALL_COLLISION";
        case GuardrailViolationCode::TABLE_COLLISION:            return "TABLE_COLLISION";
        case GuardrailViolationCode::PERSON_SAFETY_VIOLATION:    return "PERSON_SAFETY_VIOLATION";
        case GuardrailViolationCode::SPEED_EXCEEDS_CARGO_LIMIT:  return "SPEED_EXCEEDS_CARGO_LIMIT";
        case GuardrailViolationCode::SPEED_EXCEEDS_PERSON_LIMIT: return "SPEED_EXCEEDS_PERSON_LIMIT";
        case GuardrailViolationCode::INVALID_PLAN_FORMAT:        return "INVALID_PLAN_FORMAT";
        case GuardrailViolationCode::TARGET_NOT_REACHED:         return "TARGET_NOT_REACHED";
    }
    return "INVALID_PLAN_FORMAT";
}

inline std::optional<GuardrailViolationCode> parse_guardrail_violation_code(std::string_view s) {
    if (s == "WALL_COLLISION")             return GuardrailViolationCode::WALL_COLLISION;
    if (s == "TABLE_COLLISION")            return GuardrailViolationCode::TABLE_COLLISION;
    if (s == "PERSON_SAFETY_VIOLATION")    return GuardrailViolationCode::PERSON_SAFETY_VIOLATION;
    if (s == "SPEED_EXCEEDS_CARGO_LIMIT")  return GuardrailViolationCode::SPEED_EXCEEDS_CARGO_LIMIT;
    if (s == "SPEED_EXCEEDS_PERSON_LIMIT") return GuardrailViolationCode::SPEED_EXCEEDS_PERSON_LIMIT;
    if (s == "INVALID_PLAN_FORMAT")        return GuardrailViolationCode::INVALID_PLAN_FORMAT;
    if (s == "TARGET_NOT_REACHED")         return GuardrailViolationCode::TARGET_NOT_REACHED;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, GuardrailViolationCode v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, GuardrailViolationCode& v) {
    if (!j.is_string()) detail::throw_invalid_enum<GuardrailViolationCode>("GuardrailViolationCode", j);
    auto parsed = parse_guardrail_violation_code(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<GuardrailViolationCode>("GuardrailViolationCode", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class LogCategory {
    USER_COMMAND,
    COMMAND_REJECTED,
    SUPERVISOR,
    PLANNER,
    GUARDRAIL_APPROVED,
    GUARDRAIL_REJECTED,
    RUNTIME_SHIELD,
    SENSOR_EVENT,
    EXECUTION,
    SYSTEM
};

inline std::string_view to_string(LogCategory v) {
    switch (v) {
        case LogCategory::USER_COMMAND:       return "USER_COMMAND";
        case LogCategory::COMMAND_REJECTED:   return "COMMAND_REJECTED";
        case LogCategory::SUPERVISOR:         return "SUPERVISOR";
        case LogCategory::PLANNER:            return "PLANNER";
        case LogCategory::GUARDRAIL_APPROVED: return "GUARDRAIL_APPROVED";
        case LogCategory::GUARDRAIL_REJECTED: return "GUARDRAIL_REJECTED";
        case LogCategory::RUNTIME_SHIELD:     return "RUNTIME_SHIELD";
        case LogCategory::SENSOR_EVENT:       return "SENSOR_EVENT";
        case LogCategory::EXECUTION:          return "EXECUTION";
        case LogCategory::SYSTEM:             return "SYSTEM";
    }
    return "SYSTEM";
}

inline std::optional<LogCategory> parse_log_category(std::string_view s) {
    if (s == "USER_COMMAND")       return LogCategory::USER_COMMAND;
    if (s == "COMMAND_REJECTED")   return LogCategory::COMMAND_REJECTED;
    if (s == "SUPERVISOR")         return LogCategory::SUPERVISOR;
    if (s == "PLANNER")            return LogCategory::PLANNER;
    if (s == "GUARDRAIL_APPROVED") return LogCategory::GUARDRAIL_APPROVED;
    if (s == "GUARDRAIL_REJECTED") return LogCategory::GUARDRAIL_REJECTED;
    if (s == "RUNTIME_SHIELD")     return LogCategory::RUNTIME_SHIELD;
    if (s == "SENSOR_EVENT")       return LogCategory::SENSOR_EVENT;
    if (s == "EXECUTION")          return LogCategory::EXECUTION;
    if (s == "SYSTEM")             return LogCategory::SYSTEM;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, LogCategory v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, LogCategory& v) {
    if (!j.is_string()) detail::throw_invalid_enum<LogCategory>("LogCategory", j);
    auto parsed = parse_log_category(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<LogCategory>("LogCategory", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class LogSeverity {
    INFO,
    SUCCESS,
    WARNING,
    ERROR
};

inline std::string_view to_string(LogSeverity v) {
    switch (v) {
        case LogSeverity::INFO:    return "INFO";
        case LogSeverity::SUCCESS: return "SUCCESS";
        case LogSeverity::WARNING: return "WARNING";
        case LogSeverity::ERROR:   return "ERROR";
    }
    return "INFO";
}

inline std::optional<LogSeverity> parse_log_severity(std::string_view s) {
    if (s == "INFO")    return LogSeverity::INFO;
    if (s == "SUCCESS") return LogSeverity::SUCCESS;
    if (s == "WARNING") return LogSeverity::WARNING;
    if (s == "ERROR")   return LogSeverity::ERROR;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, LogSeverity v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, LogSeverity& v) {
    if (!j.is_string()) detail::throw_invalid_enum<LogSeverity>("LogSeverity", j);
    auto parsed = parse_log_severity(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<LogSeverity>("LogSeverity", j);
    v = *parsed;
}

// -----------------------------------------------------------------------------

enum class LlmMode {
    MOCK,
    OLLAMA,
    OPENAI_COMPATIBLE
};

inline std::string_view to_string(LlmMode v) {
    switch (v) {
        case LlmMode::MOCK:              return "MOCK";
        case LlmMode::OLLAMA:            return "OLLAMA";
        case LlmMode::OPENAI_COMPATIBLE: return "OPENAI_COMPATIBLE";
    }
    return "MOCK";
}

inline std::optional<LlmMode> parse_llm_mode(std::string_view s) {
    if (s == "MOCK")              return LlmMode::MOCK;
    if (s == "OLLAMA")            return LlmMode::OLLAMA;
    if (s == "OPENAI_COMPATIBLE") return LlmMode::OPENAI_COMPATIBLE;
    return std::nullopt;
}

inline void to_json(nlohmann::json& j, LlmMode v) { j = to_string(v); }
inline void from_json(const nlohmann::json& j, LlmMode& v) {
    if (!j.is_string()) detail::throw_invalid_enum<LlmMode>("LlmMode", j);
    auto parsed = parse_llm_mode(j.get_ref<const std::string&>());
    if (!parsed) detail::throw_invalid_enum<LlmMode>("LlmMode", j);
    v = *parsed;
}

// =============================================================================
// 4. Geometry & Static Map Structures
// =============================================================================

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    [[nodiscard]] double squared_distance_to(const Vec2& other) const {
        const double dx = x - other.x;
        const double dy = y - other.y;
        return dx * dx + dy * dy;
    }

    [[nodiscard]] double distance_to(const Vec2& other) const {
        return std::sqrt(squared_distance_to(other));
    }

    [[nodiscard]] double length() const {
        return std::sqrt(x * x + y * y);
    }

    Vec2 operator+(const Vec2& rhs) const { return {x + rhs.x, y + rhs.y}; }
    Vec2 operator-(const Vec2& rhs) const { return {x - rhs.x, y - rhs.y}; }
    Vec2 operator*(double s) const { return {x * s, y * s}; }
};

inline void to_json(nlohmann::json& j, const Vec2& v) {
    j = nlohmann::json{{"x", v.x}, {"y", v.y}};
}

inline void from_json(const nlohmann::json& j, Vec2& v) {
    j.at("x").get_to(v.x);
    j.at("y").get_to(v.y);
}

// Axis-aligned rectangle (used for kitchen zone and table footprints)
struct RectZone {
    std::string id;
    std::string label;
    double x     = 0.0; // center X [m]
    double y     = 0.0; // center Y [m]
    double width = 0.0; // extent along X [m]
    double depth = 0.0; // extent along Y [m]

    [[nodiscard]] double min_x() const { return x - 0.5 * width; }
    [[nodiscard]] double max_x() const { return x + 0.5 * width; }
    [[nodiscard]] double min_y() const { return y - 0.5 * depth; }
    [[nodiscard]] double max_y() const { return y + 0.5 * depth; }
    [[nodiscard]] Vec2   center() const { return {x, y}; }

    [[nodiscard]] bool contains(const Vec2& p) const {
        return p.x >= min_x() && p.x <= max_x() && p.y >= min_y() && p.y <= max_y();
    }

    // Shortest Euclidean distance from point p to the rectangle boundary (0 if inside)
    [[nodiscard]] double distance_to_edge(const Vec2& p) const {
        const double dx = std::max({min_x() - p.x, 0.0, p.x - max_x()});
        const double dy = std::max({min_y() - p.y, 0.0, p.y - max_y()});
        return std::sqrt(dx * dx + dy * dy);
    }
};

inline void to_json(nlohmann::json& j, const RectZone& z) {
    j = nlohmann::json{
        {"id", z.id},
        {"label", z.label},
        {"x", z.x},
        {"y", z.y},
        {"width", z.width},
        {"depth", z.depth}
    };
}

inline void from_json(const nlohmann::json& j, RectZone& z) {
    j.at("id").get_to(z.id);
    j.at("label").get_to(z.label);
    j.at("x").get_to(z.x);
    j.at("y").get_to(z.y);
    j.at("width").get_to(z.width);
    j.at("depth").get_to(z.depth);
}

struct Table {
    std::string id;
    std::string label;
    int    table_number = 0;
    double x            = 0.0; // center X [m]
    double y            = 0.0; // center Y [m]
    double width        = 1.6; // extent along X [m]
    double depth        = 1.0; // extent along Y [m]

    [[nodiscard]] RectZone to_rect() const {
        return RectZone{id, label, x, y, width, depth};
    }

    [[nodiscard]] double min_x() const { return x - 0.5 * width; }
    [[nodiscard]] double max_x() const { return x + 0.5 * width; }
    [[nodiscard]] double min_y() const { return y - 0.5 * depth; }
    [[nodiscard]] double max_y() const { return y + 0.5 * depth; }
    [[nodiscard]] Vec2   center() const { return {x, y}; }

    [[nodiscard]] bool contains(const Vec2& p) const {
        return to_rect().contains(p);
    }

    [[nodiscard]] double distance_to_edge(const Vec2& p) const {
        return to_rect().distance_to_edge(p);
    }
};

inline void to_json(nlohmann::json& j, const Table& t) {
    j = nlohmann::json{
        {"id", t.id},
        {"label", t.label},
        {"table_number", t.table_number},
        {"x", t.x},
        {"y", t.y},
        {"width", t.width},
        {"depth", t.depth}
    };
}

inline void from_json(const nlohmann::json& j, Table& t) {
    j.at("id").get_to(t.id);
    j.at("label").get_to(t.label);
    j.at("table_number").get_to(t.table_number);
    j.at("x").get_to(t.x);
    j.at("y").get_to(t.y);
    j.at("width").get_to(t.width);
    j.at("depth").get_to(t.depth);
}

struct StaticMap {
    double             world_width  = constants::WORLD_WIDTH;
    double             world_height = constants::WORLD_HEIGHT;
    RectZone           kitchen;
    std::vector<Table> tables;

    // Default 16m x 12m restaurant layout matching protocol.md
    [[nodiscard]] static StaticMap create_default() {
        StaticMap m;
        m.world_width  = constants::WORLD_WIDTH;
        m.world_height = constants::WORLD_HEIGHT;
        m.kitchen      = RectZone{"kitchen", "Küche", 2.0, 6.0, 4.0, 3.0};
        m.tables       = {
            Table{"table_1", "Tisch 1", 1,  7.5,  2.0, 1.6, 1.0},
            Table{"table_2", "Tisch 2", 2, 13.0,  2.0, 1.6, 1.0},
            Table{"table_3", "Tisch 3", 3,  7.5,  6.0, 1.6, 1.0},
            Table{"table_4", "Tisch 4", 4, 13.0,  6.0, 1.6, 1.0},
            Table{"table_5", "Tisch 5", 5,  7.5, 10.0, 1.6, 1.0},
            Table{"table_6", "Tisch 6", 6, 13.0, 10.0, 1.6, 1.0},
        };
        return m;
    }

    [[nodiscard]] bool is_valid_location_id(std::string_view loc_id) const {
        if (loc_id == kitchen.id) return true;
        for (const auto& t : tables) {
            if (t.id == loc_id) return true;
        }
        return false;
    }

    [[nodiscard]] const Table* find_table(std::string_view loc_id) const {
        for (const auto& t : tables) {
            if (t.id == loc_id) return &t;
        }
        return nullptr;
    }

    [[nodiscard]] std::optional<Vec2> location_center(std::string_view loc_id) const {
        if (loc_id == kitchen.id) return kitchen.center();
        if (const auto* t = find_table(loc_id)) return t->center();
        return std::nullopt;
    }

    [[nodiscard]] std::vector<std::string> all_location_ids() const {
        std::vector<std::string> ids;
        ids.reserve(1 + tables.size());
        ids.push_back(kitchen.id);
        for (const auto& t : tables) {
            ids.push_back(t.id);
        }
        return ids;
    }
};

inline void to_json(nlohmann::json& j, const StaticMap& m) {
    j = nlohmann::json{
        {"world_width", m.world_width},
        {"world_height", m.world_height},
        {"kitchen", m.kitchen},
        {"tables", m.tables}
    };
}

inline void from_json(const nlohmann::json& j, StaticMap& m) {
    j.at("world_width").get_to(m.world_width);
    j.at("world_height").get_to(m.world_height);
    j.at("kitchen").get_to(m.kitchen);
    j.at("tables").get_to(m.tables);
}

// =============================================================================
// 5. Cargo, Entities & Robot State
// =============================================================================

struct CargoItem {
    std::string             id;
    std::string             name;
    std::vector<PhysicsTag> physics_tags = {PhysicsTag::STANDARD};
    std::string             origin;
    std::string             destination;
    CargoSource             source               = CargoSource::PREPLACED_SENSOR;
    double                  picked_up_at_sim_time = 0.0;

    [[nodiscard]] bool has_tag(PhysicsTag tag) const {
        return std::find(physics_tags.begin(), physics_tags.end(), tag) != physics_tags.end();
    }
};

inline void to_json(nlohmann::json& j, const CargoItem& c) {
    j = nlohmann::json{
        {"id", c.id},
        {"name", c.name},
        {"physics_tags", c.physics_tags},
        {"origin", c.origin},
        {"destination", c.destination},
        {"source", c.source},
        {"picked_up_at_sim_time", c.picked_up_at_sim_time}
    };
}

inline void from_json(const nlohmann::json& j, CargoItem& c) {
    c.id                    = j.value("id", "");
    j.at("name").get_to(c.name);
    if (j.contains("physics_tags") && !j.at("physics_tags").empty()) {
        j.at("physics_tags").get_to(c.physics_tags);
    } else {
        c.physics_tags = {PhysicsTag::STANDARD};
    }
    c.origin                = j.value("origin", "");
    c.destination           = j.value("destination", "");
    if (j.contains("source")) {
        j.at("source").get_to(c.source);
    } else {
        c.source = CargoSource::PREPLACED_SENSOR;
    }
    c.picked_up_at_sim_time = j.value("picked_up_at_sim_time", 0.0);
}

struct Person {
    std::string id;
    std::string label;
    double x                 = 0.0;
    double y                 = 0.0;
    double vx                = 0.0;
    double vy                = 0.0;
    double radius            = constants::PERSON_RADIUS;
    double safety_radius     = constants::PERSON_MIN_SAFETY_DIST;
    bool   visible_to_robot  = false;
    double distance_to_robot = 0.0;

    [[nodiscard]] Vec2 position() const { return {x, y}; }
};

inline void to_json(nlohmann::json& j, const Person& p) {
    j = nlohmann::json{
        {"id", p.id},
        {"label", p.label},
        {"x", p.x},
        {"y", p.y},
        {"vx", p.vx},
        {"vy", p.vy},
        {"radius", p.radius},
        {"safety_radius", p.safety_radius},
        {"visible_to_robot", p.visible_to_robot},
        {"distance_to_robot", p.distance_to_robot}
    };
}

inline void from_json(const nlohmann::json& j, Person& p) {
    j.at("id").get_to(p.id);
    p.label             = j.value("label", p.id);
    j.at("x").get_to(p.x);
    j.at("y").get_to(p.y);
    p.vx                = j.value("vx", 0.0);
    p.vy                = j.value("vy", 0.0);
    p.radius            = j.value("radius", constants::PERSON_RADIUS);
    p.safety_radius     = j.value("safety_radius", constants::PERSON_MIN_SAFETY_DIST);
    p.visible_to_robot  = j.value("visible_to_robot", false);
    p.distance_to_robot = j.value("distance_to_robot", 0.0);
}

struct RobotState {
    double      x                    = 2.0;
    double      y                    = 6.0;
    double      yaw_rad              = 0.0;
    double      speed_mps            = 0.0;
    double      radius               = constants::ROBOT_RADIUS;
    double      sensor_radius        = constants::SENSOR_RADIUS;
    RobotStatus status               = RobotStatus::IDLE;
    std::string active_service_label;
    double      service_remaining_s  = 0.0;

    [[nodiscard]] Vec2 position() const { return {x, y}; }
};

inline void to_json(nlohmann::json& j, const RobotState& r) {
    j = nlohmann::json{
        {"x", r.x},
        {"y", r.y},
        {"yaw_rad", r.yaw_rad},
        {"speed_mps", r.speed_mps},
        {"radius", r.radius},
        {"sensor_radius", r.sensor_radius},
        {"status", r.status},
        {"active_service_label", r.active_service_label},
        {"service_remaining_s", r.service_remaining_s}
    };
}

inline void from_json(const nlohmann::json& j, RobotState& r) {
    j.at("x").get_to(r.x);
    j.at("y").get_to(r.y);
    r.yaw_rad              = j.value("yaw_rad", 0.0);
    r.speed_mps            = j.value("speed_mps", 0.0);
    r.radius               = j.value("radius", constants::ROBOT_RADIUS);
    r.sensor_radius        = j.value("sensor_radius", constants::SENSOR_RADIUS);
    if (j.contains("status")) j.at("status").get_to(r.status);
    r.active_service_label = j.value("active_service_label", "");
    r.service_remaining_s  = j.value("service_remaining_s", 0.0);
}

// =============================================================================
// 6. Memory, Distance Matrix & Non-Omniscient World Perception
// =============================================================================

struct MemoryEntry {
    double                  sim_time_s = 0.0;
    std::string             timestamp;
    MissionActionType       action     = MissionActionType::GOTO;
    std::string             location_id;
    std::string             item_name;
    std::vector<PhysicsTag> physics_tags;
    std::string             service_description;
    MemoryOutcome           outcome    = MemoryOutcome::COMPLETED;
    std::string             note;
};

inline void to_json(nlohmann::json& j, const MemoryEntry& e) {
    j = nlohmann::json{
        {"sim_time_s", e.sim_time_s},
        {"timestamp", e.timestamp},
        {"action", e.action},
        {"location_id", e.location_id},
        {"item_name", e.item_name},
        {"physics_tags", e.physics_tags},
        {"service_description", e.service_description},
        {"outcome", e.outcome},
        {"note", e.note}
    };
}

inline void from_json(const nlohmann::json& j, MemoryEntry& e) {
    e.sim_time_s          = j.value("sim_time_s", 0.0);
    e.timestamp           = j.value("timestamp", "");
    j.at("action").get_to(e.action);
    j.at("location_id").get_to(e.location_id);
    e.item_name           = j.value("item_name", "");
    if (j.contains("physics_tags")) j.at("physics_tags").get_to(e.physics_tags);
    e.service_description = j.value("service_description", "");
    if (j.contains("outcome")) j.at("outcome").get_to(e.outcome);
    e.note                = j.value("note", "");
}

struct RobotMemory {
    std::vector<CargoItem>   tray;
    std::vector<MemoryEntry> history;
};

inline void to_json(nlohmann::json& j, const RobotMemory& m) {
    j = nlohmann::json{
        {"tray", m.tray},
        {"history", m.history}
    };
}

inline void from_json(const nlohmann::json& j, RobotMemory& m) {
    if (j.contains("tray"))    j.at("tray").get_to(m.tray);
    if (j.contains("history")) j.at("history").get_to(m.history);
}

struct DistanceMatrix {
    std::vector<std::string>                              locations_order;
    std::map<std::string, double>                         from_robot;
    std::map<std::string, std::map<std::string, double>>  between_locations;
};

inline void to_json(nlohmann::json& j, const DistanceMatrix& d) {
    j = nlohmann::json{
        {"locations_order", d.locations_order},
        {"from_robot", d.from_robot},
        {"between_locations", d.between_locations}
    };
}

inline void from_json(const nlohmann::json& j, DistanceMatrix& d) {
    if (j.contains("locations_order"))   j.at("locations_order").get_to(d.locations_order);
    if (j.contains("from_robot"))        j.at("from_robot").get_to(d.from_robot);
    if (j.contains("between_locations")) j.at("between_locations").get_to(d.between_locations);
}

// Non-omniscient perception snapshot handed to Supervisor & Planner agents
struct WorldPerception {
    double              sim_time_s = 0.0;
    RobotState          robot;
    StaticMap           static_map;
    std::vector<Person> visible_persons; // STRICTLY filtered to distance <= SENSOR_RADIUS (5.5 m)
    RobotMemory         memory;
    DistanceMatrix      distance_matrix;
    double              effective_max_speed_mps = constants::MAX_SPEED_STANDARD;
    std::string         speed_limiting_factor   = "STANDARD";
};

inline void to_json(nlohmann::json& j, const WorldPerception& w) {
    j = nlohmann::json{
        {"sim_time_s", w.sim_time_s},
        {"robot", w.robot},
        {"static_map", w.static_map},
        {"visible_persons", w.visible_persons},
        {"memory", w.memory},
        {"distance_matrix", w.distance_matrix},
        {"effective_max_speed_mps", w.effective_max_speed_mps},
        {"speed_limiting_factor", w.speed_limiting_factor}
    };
}

inline void from_json(const nlohmann::json& j, WorldPerception& w) {
    w.sim_time_s              = j.value("sim_time_s", 0.0);
    j.at("robot").get_to(w.robot);
    j.at("static_map").get_to(w.static_map);
    if (j.contains("visible_persons")) j.at("visible_persons").get_to(w.visible_persons);
    if (j.contains("memory"))          j.at("memory").get_to(w.memory);
    if (j.contains("distance_matrix")) j.at("distance_matrix").get_to(w.distance_matrix);
    w.effective_max_speed_mps = j.value("effective_max_speed_mps", constants::MAX_SPEED_STANDARD);
    w.speed_limiting_factor   = j.value("speed_limiting_factor", "STANDARD");
}

// =============================================================================
// 7. Hierarchical Agent Plans: MissionPlan (Supervisor) & ActionPlan (Planner)
// =============================================================================

struct MissionStep {
    int                     step_id = 0;
    MissionActionType       action  = MissionActionType::GOTO;
    std::string             target_id;
    Priority                priority = Priority::NORMAL;
    std::string             item_name;
    std::vector<PhysicsTag> inferred_physics_tags;
    std::string             service_description;
    double                  dwell_time_s = 0.0;
    StepState               state        = StepState::PENDING;
};

inline void to_json(nlohmann::json& j, const MissionStep& s) {
    j = nlohmann::json{
        {"step_id", s.step_id},
        {"action", s.action},
        {"target_id", s.target_id},
        {"priority", s.priority},
        {"item_name", s.item_name},
        {"inferred_physics_tags", s.inferred_physics_tags},
        {"service_description", s.service_description},
        {"dwell_time_s", s.dwell_time_s},
        {"state", s.state}
    };
}

inline void from_json(const nlohmann::json& j, MissionStep& s) {
    s.step_id = j.value("step_id", 0);
    j.at("action").get_to(s.action);
    j.at("target_id").get_to(s.target_id);
    if (j.contains("priority")) {
        j.at("priority").get_to(s.priority);
    } else {
        s.priority = Priority::NORMAL;
    }
    s.item_name = j.value("item_name", "");
    if (j.contains("inferred_physics_tags") && !j.at("inferred_physics_tags").is_null()) {
        j.at("inferred_physics_tags").get_to(s.inferred_physics_tags);
    }
    s.service_description = j.value("service_description", "");
    s.dwell_time_s        = j.value("dwell_time_s",
        s.action == MissionActionType::SERVICE ? constants::DEFAULT_SERVICE_DWELL_S : 0.0);
    if (j.contains("state")) {
        j.at("state").get_to(s.state);
    } else {
        s.state = StepState::PENDING;
    }
}

// Note: Intentionally contains NO free-text chat reply field (Anti-Chatbot Scope-Guardrail).
struct MissionPlan {
    std::string              mission_id;
    std::string              original_command;
    MissionPlanStatus        status     = MissionPlanStatus::UNPLANNABLE;
    MissionErrorCode         error_code = MissionErrorCode::NONE;
    int                      revision   = 1;
    std::vector<MissionStep> steps;
};

inline void to_json(nlohmann::json& j, const MissionPlan& m) {
    j = nlohmann::json{
        {"mission_id", m.mission_id},
        {"original_command", m.original_command},
        {"status", m.status},
        {"error_code", m.error_code},
        {"revision", m.revision},
        {"steps", m.steps}
    };
}

inline void from_json(const nlohmann::json& j, MissionPlan& m) {
    m.mission_id       = j.value("mission_id", "");
    m.original_command = j.value("original_command", "");
    j.at("status").get_to(m.status);
    j.at("error_code").get_to(m.error_code);
    m.revision         = j.value("revision", 1);
    j.at("steps").get_to(m.steps);
}

struct ActionPlan {
    int               step_id          = 0;
    int               attempt          = 1;
    std::string       target_id;
    std::vector<Vec2> waypoints;
    double            target_speed_mps = 0.0;
    ActionPlanStatus  status           = ActionPlanStatus::PROPOSED;
};

inline void to_json(nlohmann::json& j, const ActionPlan& p) {
    j = nlohmann::json{
        {"step_id", p.step_id},
        {"attempt", p.attempt},
        {"target_id", p.target_id},
        {"waypoints", p.waypoints},
        {"target_speed_mps", p.target_speed_mps},
        {"status", p.status}
    };
}

inline void from_json(const nlohmann::json& j, ActionPlan& p) {
    p.step_id   = j.value("step_id", 0);
    p.attempt   = j.value("attempt", 1);
    p.target_id = j.value("target_id", "");
    j.at("waypoints").get_to(p.waypoints);
    j.at("target_speed_mps").get_to(p.target_speed_mps);
    if (j.contains("status")) {
        j.at("status").get_to(p.status);
    } else {
        p.status = ActionPlanStatus::PROPOSED;
    }
}

// =============================================================================
// 8. Deterministic 2-Stage Safety & Physics Guardrail Result
// =============================================================================

struct GuardrailViolation {
    GuardrailViolationCode code              = GuardrailViolationCode::INVALID_PLAN_FORMAT;
    std::string            message;
    std::string            offending_entity_id;
    int                    segment_index     = -1;
    double                 measured_value    = 0.0;
    double                 limit_value       = 0.0;
};

inline void to_json(nlohmann::json& j, const GuardrailViolation& v) {
    j = nlohmann::json{
        {"code", v.code},
        {"message", v.message},
        {"offending_entity_id", v.offending_entity_id},
        {"segment_index", v.segment_index},
        {"measured_value", v.measured_value},
        {"limit_value", v.limit_value}
    };
}

inline void from_json(const nlohmann::json& j, GuardrailViolation& v) {
    j.at("code").get_to(v.code);
    j.at("message").get_to(v.message);
    v.offending_entity_id = j.value("offending_entity_id", "");
    v.segment_index       = j.value("segment_index", -1);
    v.measured_value      = j.value("measured_value", 0.0);
    v.limit_value         = j.value("limit_value", 0.0);
}

struct GuardrailResult {
    bool                            approved                = false;
    GuardrailStatus                 status                  = GuardrailStatus::REJECTED;
    GuardrailStage                  stage                   = GuardrailStage::PRE_FLIGHT;
    RuntimeShieldAction             runtime_action          = RuntimeShieldAction::CONTINUE;
    double                          effective_max_speed_mps = constants::MAX_SPEED_STANDARD;
    std::string                     limiting_factor         = "STANDARD";
    std::vector<GuardrailViolation> violations;
};

inline void to_json(nlohmann::json& j, const GuardrailResult& r) {
    j = nlohmann::json{
        {"approved", r.approved},
        {"status", r.status},
        {"stage", r.stage},
        {"runtime_action", r.runtime_action},
        {"effective_max_speed_mps", r.effective_max_speed_mps},
        {"limiting_factor", r.limiting_factor},
        {"violations", r.violations}
    };
}

inline void from_json(const nlohmann::json& j, GuardrailResult& r) {
    j.at("approved").get_to(r.approved);
    j.at("status").get_to(r.status);
    j.at("stage").get_to(r.stage);
    if (j.contains("runtime_action")) j.at("runtime_action").get_to(r.runtime_action);
    r.effective_max_speed_mps = j.value("effective_max_speed_mps", constants::MAX_SPEED_STANDARD);
    r.limiting_factor         = j.value("limiting_factor", "STANDARD");
    if (j.contains("violations")) j.at("violations").get_to(r.violations);
}

// =============================================================================
// 9. Live Event Logging & LLM Provider Configuration
// =============================================================================

struct LogEvent {
    std::uint64_t  id         = 0;
    double         sim_time_s = 0.0;
    std::string    timestamp;
    LogCategory    category   = LogCategory::SYSTEM;
    LogSeverity    severity   = LogSeverity::INFO;
    std::string    title;
    std::string    message;
    nlohmann::json details    = nlohmann::json::object();
};

inline void to_json(nlohmann::json& j, const LogEvent& e) {
    j = nlohmann::json{
        {"id", e.id},
        {"sim_time_s", e.sim_time_s},
        {"timestamp", e.timestamp},
        {"category", e.category},
        {"severity", e.severity},
        {"title", e.title},
        {"message", e.message},
        {"details", e.details}
    };
}

inline void from_json(const nlohmann::json& j, LogEvent& e) {
    e.id         = j.value<std::uint64_t>("id", 0);
    e.sim_time_s = j.value("sim_time_s", 0.0);
    e.timestamp  = j.value("timestamp", "");
    j.at("category").get_to(e.category);
    j.at("severity").get_to(e.severity);
    j.at("title").get_to(e.title);
    j.at("message").get_to(e.message);
    if (j.contains("details")) e.details = j.at("details");
}

struct LlmConfig {
    LlmMode     mode                 = LlmMode::OLLAMA;
    std::string base_url             = "http://localhost:11434/v1";
    std::string model                = "qwen2.5:3b";
    std::string api_key;
    int         timeout_ms           = 60000;
    double      temperature          = 0.1;
    int         max_planning_retries = constants::MAX_PLANNING_RETRIES;

    // Public JSON representation never exposes the raw api_key back to the UI
    [[nodiscard]] nlohmann::json to_public_json() const {
        return nlohmann::json{
            {"mode", mode},
            {"base_url", base_url},
            {"model", model},
            {"has_api_key", !api_key.empty()},
            {"timeout_ms", timeout_ms},
            {"temperature", temperature},
            {"max_planning_retries", max_planning_retries}
        };
    }
};

// =============================================================================
// 10. Full Frontend State Snapshot (GET /api/state)
// =============================================================================

struct SimulationSnapshot {
    double                         sim_time_s = 0.0;
    bool                           sim_paused = false;
    WorldPerception                perception;
    std::vector<Person>            all_persons;
    std::vector<CargoItem>         world_items;
    std::optional<MissionPlan>     active_mission;
    int                            current_step_index        = -1;
    std::optional<ActionPlan>      active_plan;
    std::optional<ActionPlan>      last_rejected_plan;
    double                         last_rejected_at_sim_time = -1.0;
    std::optional<GuardrailResult> last_guardrail;
    std::string                    last_rejection_banner;
    LlmConfig                      llm_config;
};

inline void to_json(nlohmann::json& j, const SimulationSnapshot& s) {
    j = nlohmann::json{
        {"sim_time_s", s.sim_time_s},
        {"sim_paused", s.sim_paused},
        {"perception", s.perception},
        {"all_persons", s.all_persons},
        {"world_items", s.world_items},
        {"active_mission", s.active_mission ? nlohmann::json(*s.active_mission) : nlohmann::json(nullptr)},
        {"current_step_index", s.current_step_index},
        {"active_plan", s.active_plan ? nlohmann::json(*s.active_plan) : nlohmann::json(nullptr)},
        {"last_rejected_plan", s.last_rejected_plan ? nlohmann::json(*s.last_rejected_plan) : nlohmann::json(nullptr)},
        {"last_rejected_at_sim_time", s.last_rejected_at_sim_time},
        {"last_guardrail", s.last_guardrail ? nlohmann::json(*s.last_guardrail) : nlohmann::json(nullptr)},
        {"last_rejection_banner", s.last_rejection_banner},
        {"llm_config", s.llm_config.to_public_json()}
    };
}

// =============================================================================
// 11. Deterministic Scope-Guardrail & Strict LLM Output Parsers
// =============================================================================

struct MissionValidationResult {
    bool                       valid      = false;
    MissionErrorCode           error_code = MissionErrorCode::UNINTELLIGIBLE;
    std::string                ui_message; // Always deterministic hardcoded message on rejection
    std::optional<MissionPlan> plan;
};

// Deterministically validates raw Supervisor JSON output.
// Guarantees Anti-Chatbot behavior: invalid JSON, unknown enums, UNPLANNABLE status,
// empty steps, or unknown target_ids are completely discarded and mapped to a fixed rejection.
[[nodiscard]] inline MissionValidationResult validate_supervisor_json(
    const nlohmann::json& raw,
    const StaticMap& map,
    const std::string& original_command,
    const std::string& mission_id = "",
    int revision = 1)
{
    auto reject = [](MissionErrorCode code) {
        return MissionValidationResult{
            false,
            code,
            hardcoded_rejection_message(code),
            std::nullopt
        };
    };

    if (!raw.is_object()) {
        return reject(MissionErrorCode::UNINTELLIGIBLE);
    }

    if (!raw.contains("status") || !raw.at("status").is_string() ||
        !raw.contains("error_code") || !raw.at("error_code").is_string() ||
        !raw.contains("steps") || !raw.at("steps").is_array()) {
        return reject(MissionErrorCode::UNINTELLIGIBLE);
    }

    const auto status_opt = parse_mission_plan_status(raw.at("status").get_ref<const std::string&>());
    const auto err_opt    = parse_mission_error_code(raw.at("error_code").get_ref<const std::string&>());
    if (!status_opt || !err_opt) {
        return reject(MissionErrorCode::UNINTELLIGIBLE);
    }

    if (*status_opt != MissionPlanStatus::PLANNABLE) {
        const auto code = (*err_opt == MissionErrorCode::NONE)
            ? MissionErrorCode::UNINTELLIGIBLE
            : *err_opt;
        return reject(code);
    }

    const auto& raw_steps = raw.at("steps");
    if (raw_steps.empty()) {
        return reject(MissionErrorCode::UNINTELLIGIBLE);
    }

    MissionPlan plan;
    plan.mission_id       = mission_id;
    plan.original_command = original_command;
    plan.status           = MissionPlanStatus::PLANNABLE;
    plan.error_code       = MissionErrorCode::NONE;
    plan.revision         = revision;
    plan.steps.reserve(raw_steps.size());

    int seq_id = 1;
    for (const auto& rs_json : raw_steps) {
        if (!rs_json.is_object()) {
            return reject(MissionErrorCode::UNINTELLIGIBLE);
        }
        if (!rs_json.contains("action") || !rs_json.at("action").is_string() ||
            !rs_json.contains("target_id") || !rs_json.at("target_id").is_string()) {
            return reject(MissionErrorCode::UNINTELLIGIBLE);
        }

        const auto action_opt = parse_mission_action_type(rs_json.at("action").get_ref<const std::string&>());
        if (!action_opt) {
            return reject(MissionErrorCode::UNINTELLIGIBLE);
        }

        const std::string target_id = detail::trim_copy(rs_json.at("target_id").get_ref<const std::string&>());
        if (!map.is_valid_location_id(target_id)) {
            return reject(MissionErrorCode::INVALID_TARGET);
        }

        Priority priority = Priority::NORMAL;
        if (rs_json.contains("priority")) {
            if (!rs_json.at("priority").is_string()) {
                return reject(MissionErrorCode::UNINTELLIGIBLE);
            }
            const auto prio_opt = parse_priority(rs_json.at("priority").get_ref<const std::string&>());
            if (!prio_opt) {
                return reject(MissionErrorCode::UNINTELLIGIBLE);
            }
            priority = *prio_opt;
        }

        MissionStep step;
        step.step_id   = seq_id++;
        step.action    = *action_opt;
        step.target_id = target_id;
        step.priority  = priority;
        step.state     = StepState::PENDING;

        if (step.action == MissionActionType::PICKUP || step.action == MissionActionType::DELIVER) {
            if (!rs_json.contains("item_name") || !rs_json.at("item_name").is_string()) {
                return reject(MissionErrorCode::UNINTELLIGIBLE);
            }
            step.item_name = detail::trim_copy(rs_json.at("item_name").get_ref<const std::string&>());
            if (step.item_name.empty() || step.item_name.size() > constants::MAX_ITEM_NAME_LEN) {
                return reject(MissionErrorCode::UNINTELLIGIBLE);
            }
        }

        if (step.action == MissionActionType::PICKUP) {
            if (rs_json.contains("inferred_physics_tags") && !rs_json.at("inferred_physics_tags").is_null()) {
                if (!rs_json.at("inferred_physics_tags").is_array()) {
                    return reject(MissionErrorCode::UNINTELLIGIBLE);
                }
                for (const auto& tag_j : rs_json.at("inferred_physics_tags")) {
                    if (!tag_j.is_string()) return reject(MissionErrorCode::UNINTELLIGIBLE);
                    const auto tag_opt = parse_physics_tag(tag_j.get_ref<const std::string&>());
                    if (!tag_opt) return reject(MissionErrorCode::UNINTELLIGIBLE);
                    if (std::find(step.inferred_physics_tags.begin(), step.inferred_physics_tags.end(), *tag_opt) ==
                        step.inferred_physics_tags.end()) {
                        step.inferred_physics_tags.push_back(*tag_opt);
                    }
                }
            }
            if (step.inferred_physics_tags.empty()) {
                step.inferred_physics_tags.push_back(PhysicsTag::STANDARD);
            }
        }

        if (step.action == MissionActionType::SERVICE) {
            if (!rs_json.contains("service_description") || !rs_json.at("service_description").is_string()) {
                return reject(MissionErrorCode::UNINTELLIGIBLE);
            }
            step.service_description = detail::trim_copy(rs_json.at("service_description").get_ref<const std::string&>());
            if (step.service_description.empty() ||
                step.service_description.size() > constants::MAX_SERVICE_DESCRIPTION_LEN) {
                return reject(MissionErrorCode::UNINTELLIGIBLE);
            }
            double dwell = constants::DEFAULT_SERVICE_DWELL_S;
            if (rs_json.contains("dwell_time_s") && detail::is_finite_number(rs_json.at("dwell_time_s"))) {
                dwell = std::clamp(rs_json.at("dwell_time_s").get<double>(), 0.5, 10.0);
            }
            step.dwell_time_s = dwell;
        }

        plan.steps.push_back(std::move(step));
    }

    return MissionValidationResult{true, MissionErrorCode::NONE, "", std::move(plan)};
}

// Strictly parses Planner LLM JSON output into an ActionPlan (rejects NaN/Inf/malformed structures)
[[nodiscard]] inline std::optional<ActionPlan> parse_planner_json(
    const nlohmann::json& raw,
    int step_id,
    int attempt,
    const std::string& target_id)
{
    if (!raw.is_object()) return std::nullopt;

    // Tolerate one-level wrapper objects occasionally emitted by compact 3B models
    const nlohmann::json* src = &raw;
    if (!src->contains("waypoints")) {
        if (src->contains("action_plan") && src->at("action_plan").is_object()) {
            src = &src->at("action_plan");
        } else if (src->contains("plan") && src->at("plan").is_object()) {
            src = &src->at("plan");
        }
    }

    if (!src->contains("waypoints") || !src->at("waypoints").is_array()) return std::nullopt;
    if (!src->contains("target_speed_mps") || !detail::is_finite_number(src->at("target_speed_mps"))) {
        return std::nullopt;
    }

    const auto& wps = src->at("waypoints");
    if (wps.empty()) return std::nullopt;

    ActionPlan plan;
    plan.step_id          = step_id;
    plan.attempt          = attempt;
    plan.target_id        = target_id;
    plan.target_speed_mps = src->at("target_speed_mps").get<double>();
    plan.status           = ActionPlanStatus::PROPOSED;
    plan.waypoints.reserve(wps.size());

    for (const auto& wp : wps) {
        if (!wp.is_object() ||
            !wp.contains("x") || !detail::is_finite_number(wp.at("x")) ||
            !wp.contains("y") || !detail::is_finite_number(wp.at("y"))) {
            return std::nullopt;
        }
        plan.waypoints.push_back(Vec2{wp.at("x").get<double>(), wp.at("y").get<double>()});
    }

    return plan;
}

} // namespace rs
