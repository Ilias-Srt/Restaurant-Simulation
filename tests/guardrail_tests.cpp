#include <cmath>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "backend/guardrail.hpp"
#include "backend/simulation.hpp"
#include "backend/types.hpp"

namespace {

int g_passed = 0;
int g_failed = 0;

void fail_assert(const char* expr, int line, const std::string& detail = "") {
    std::ostringstream oss;
    oss << "Assertion failed at line " << line << ": " << expr;
    if (!detail.empty()) oss << " (" << detail << ")";
    throw std::runtime_error(oss.str());
}

#define CHECK(expr)                                                   \
    do {                                                              \
        if (!(expr)) {                                                \
            fail_assert(#expr, __LINE__);                             \
        }                                                             \
    } while (false)

#define CHECK_NEAR(actual, expected, tol)                             \
    do {                                                              \
        const double _a = (actual);                                   \
        const double _e = (expected);                                 \
        if (std::abs(_a - _e) > (tol)) {                              \
            fail_assert(#actual " ~= " #expected, __LINE__,           \
                        "got=" + std::to_string(_a) +                 \
                        ", expected=" + std::to_string(_e));          \
        }                                                             \
    } while (false)

template <typename Fn>
void run_test(const std::string& name, Fn&& fn) {
    try {
        fn();
        ++g_passed;
        std::cout << "[PASS] " << name << "\n";
    } catch (const std::exception& ex) {
        ++g_failed;
        std::cerr << "[FAIL] " << name << " -> " << ex.what() << "\n";
    }
}

rs::CargoItem make_item(const std::string& name, std::vector<rs::PhysicsTag> tags) {
    rs::CargoItem c;
    c.id           = "test_item";
    c.name         = name;
    c.physics_tags = std::move(tags);
    c.origin       = "kitchen";
    return c;
}

bool has_violation(const rs::GuardrailResult& res, rs::GuardrailViolationCode code) {
    for (const auto& v : res.violations) {
        if (v.code == code) return true;
    }
    return false;
}

// =============================================================================
// 1. Speed Limit Precedence & Conflict Matrix Tests
// =============================================================================

void test_speed_limit_precedence_all_conflicts() {
    constexpr double kFar = 10.0;

    // Empty tray & no nearby person -> 1.2 m/s
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit({}, kFar);
        CHECK_NEAR(s.effective_max_speed_mps, 1.2, 1e-6);
        CHECK(s.limiting_factor == "STANDARD");
    }

    // STANDARD only -> 1.2 m/s
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Besteck", {rs::PhysicsTag::STANDARD})}, kFar);
        CHECK_NEAR(s.effective_max_speed_mps, 1.2, 1e-6);
        CHECK(s.limiting_factor == "STANDARD");
    }

    // TIME_CRITICAL alone (e.g. Steak) -> 1.5 m/s
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Steak", {rs::PhysicsTag::TIME_CRITICAL})}, kFar);
        CHECK_NEAR(s.effective_max_speed_mps, 1.5, 1e-6);
        CHECK(s.limiting_factor == "TIME_CRITICAL");
    }

    // FRAGILE_HEAVY alone (e.g. Geschirrstapel) -> 0.6 m/s
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Geschirrstapel", {rs::PhysicsTag::FRAGILE_HEAVY})}, kFar);
        CHECK_NEAR(s.effective_max_speed_mps, 0.6, 1e-6);
        CHECK(s.limiting_factor == "FRAGILE_HEAVY");
    }

    // TIME_CRITICAL + FRAGILE_HEAVY -> 0.6 m/s (physics overrides urgency)
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Heiße Teller", {rs::PhysicsTag::TIME_CRITICAL, rs::PhysicsTag::FRAGILE_HEAVY})}, kFar);
        CHECK_NEAR(s.effective_max_speed_mps, 0.6, 1e-6);
        CHECK(s.limiting_factor == "FRAGILE_HEAVY");
    }

    // TIME_CRITICAL + SPILL_SENSITIVE (Heiße Suppe!) -> 0.4 m/s (spill overrides urgency!)
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Heiße Suppe", {rs::PhysicsTag::TIME_CRITICAL, rs::PhysicsTag::SPILL_SENSITIVE})}, kFar);
        CHECK_NEAR(s.effective_max_speed_mps, 0.4, 1e-6);
        CHECK(s.limiting_factor == "SPILL_SENSITIVE");
    }

    // Multi-item tray: Steak (TIME_CRITICAL) + Randvolle Gläser (SPILL_SENSITIVE) -> 0.4 m/s
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Steak", {rs::PhysicsTag::TIME_CRITICAL}),
             make_item("Randvolle Gläser", {rs::PhysicsTag::SPILL_SENSITIVE})}, kFar);
        CHECK_NEAR(s.effective_max_speed_mps, 0.4, 1e-6);
        CHECK(s.limiting_factor == "SPILL_SENSITIVE");
    }

    // TIME_CRITICAL + Person at 1.8 m (< 2.5 m slowdown) -> 0.5 m/s (safety overrides urgency!)
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Steak", {rs::PhysicsTag::TIME_CRITICAL})}, 1.8);
        CHECK_NEAR(s.effective_max_speed_mps, 0.5, 1e-6);
        CHECK(s.limiting_factor == "PERSON_PROXIMITY");
        CHECK(s.person_slowdown_active);
        CHECK(!s.person_stop_active);
    }

    // FRAGILE_HEAVY + Person at 1.8 m -> 0.5 m/s (person safety 0.5 overrides fragile 0.6!)
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Geschirrstapel", {rs::PhysicsTag::FRAGILE_HEAVY})}, 1.8);
        CHECK_NEAR(s.effective_max_speed_mps, 0.5, 1e-6);
        CHECK(s.limiting_factor == "PERSON_PROXIMITY");
    }

    // TIME_CRITICAL + SPILL_SENSITIVE + Person at 1.8 m -> 0.4 m/s (strictest 0.4 beats 0.5!)
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Heiße Suppe", {rs::PhysicsTag::TIME_CRITICAL, rs::PhysicsTag::SPILL_SENSITIVE})}, 1.8);
        CHECK_NEAR(s.effective_max_speed_mps, 0.4, 1e-6);
        CHECK(s.limiting_factor == "SPILL_SENSITIVE");
        CHECK(s.person_slowdown_active);
    }

    // Person at 2.8 m (> 2.5 m) -> TIME_CRITICAL stays 1.5 m/s
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Steak", {rs::PhysicsTag::TIME_CRITICAL})}, 2.8);
        CHECK_NEAR(s.effective_max_speed_mps, 1.5, 1e-6);
        CHECK(s.limiting_factor == "TIME_CRITICAL");
        CHECK(!s.person_slowdown_active);
    }

    // Any cargo + Person at 0.8 m (< 1.0 m safety radius) -> 0.0 m/s hard stop
    {
        const auto s = rs::Guardrail::compute_effective_speed_limit(
            {make_item("Steak", {rs::PhysicsTag::TIME_CRITICAL})}, 0.8);
        CHECK_NEAR(s.effective_max_speed_mps, 0.0, 1e-6);
        CHECK(s.person_stop_active);
        CHECK(s.limiting_factor == "PERSON_SAFETY_STOP");
    }
}

// =============================================================================
// 2. Pre-Flight Guardrail Checks (Collisions, Safety Radius, Speed, Target)
// =============================================================================

void test_preflight_wall_and_table_collisions() {
    rs::RestaurantSimulation sim;
    sim.set_persons({});
    sim.set_robot_pose(2.0, 6.0);

    // Wall collision (x = 0.1 < robot_radius 0.35)
    {
        rs::ActionPlan plan;
        plan.target_id        = "kitchen";
        plan.waypoints        = {{0.1, 6.0}};
        plan.target_speed_mps = 0.8;
        const auto res = rs::Guardrail::check_pre_flight(plan, sim.build_perception());
        CHECK(!res.approved);
        CHECK(res.status == rs::GuardrailStatus::REJECTED);
        CHECK(has_violation(res, rs::GuardrailViolationCode::WALL_COLLISION));
    }

    // Table collision: straight through table_3 centered at (7.5, 6.0), size 1.6 x 1.0
    {
        rs::ActionPlan plan;
        plan.target_id        = "table_4";
        plan.waypoints        = {{11.5, 6.0}};
        plan.target_speed_mps = 1.0;
        const auto res = rs::Guardrail::check_pre_flight(plan, sim.build_perception());
        CHECK(!res.approved);
        CHECK(has_violation(res, rs::GuardrailViolationCode::TABLE_COLLISION));
        bool found_table3 = false;
        for (const auto& v : res.violations) {
            if (v.code == rs::GuardrailViolationCode::TABLE_COLLISION && v.offending_entity_id == "table_3") {
                found_table3 = true;
            }
        }
        CHECK(found_table3);
    }
}

void test_preflight_person_safety_and_non_omniscience() {
    rs::RestaurantSimulation sim;
    sim.set_robot_pose(2.0, 6.0);
    sim.set_persons_frozen(true);

    // Person A is at (4.5, 6.0) -> 2.5 m away (VISIBLE within 5.5 m)
    // Person B is at (10.5, 6.0) -> 8.5 m away (OUTSIDE 5.5 m sensor radius -> NOT visible!)
    rs::Person p_vis{"person_vis", "Gast Nah", 4.5, 6.0, 0.0, 0.0};
    rs::Person p_far{"person_far", "Gast Fern", 10.5, 6.0, 0.0, 0.0};
    sim.set_persons({p_vis, p_far});

    const auto perception = sim.build_perception();
    CHECK(perception.visible_persons.size() == 1);
    CHECK(perception.visible_persons[0].id == "person_vis");

    // Path directly toward table_3 passes right through person_vis at (4.5, 6.0) -> REJECTED
    {
        rs::ActionPlan plan;
        plan.target_id        = "table_3";
        plan.waypoints        = {{6.0, 6.0}};
        plan.target_speed_mps = 0.5;
        const auto res = rs::Guardrail::check_pre_flight(plan, perception);
        CHECK(!res.approved);
        CHECK(has_violation(res, rs::GuardrailViolationCode::PERSON_SAFETY_VIOLATION));
    }

    // Detour going around person_vis with >= 1.0 m clearance (y = 4.6 -> dist 1.4 m from (4.5, 6.0))
    // and speed 0.5 m/s (respecting 2.5 m person slowdown!) -> APPROVED
    {
        rs::ActionPlan plan;
        plan.target_id        = "table_3";
        plan.waypoints        = {{2.5, 4.6}, {6.2, 4.6}, {6.2, 5.8}};
        plan.target_speed_mps = 0.5;
        const auto res = rs::Guardrail::check_pre_flight(plan, perception, true);
        CHECK(res.approved);
        CHECK(res.status == rs::GuardrailStatus::APPROVED);
        CHECK_NEAR(res.effective_max_speed_mps, 0.5, 1e-6);
    }
}

void test_preflight_speed_conflicts_and_target_check() {
    rs::RestaurantSimulation sim;
    sim.set_persons({});
    sim.set_robot_pose(2.0, 6.0);

    // Pre-place "Heiße Suppe" (TIME_CRITICAL + SPILL_SENSITIVE) in kitchen & pick up
    sim.place_world_item("Heiße Suppe", "kitchen",
                         {rs::PhysicsTag::TIME_CRITICAL, rs::PhysicsTag::SPILL_SENSITIVE});
    const auto pickup = sim.execute_pickup("kitchen", "Heiße Suppe", {rs::PhysicsTag::STANDARD}, "table_3");
    CHECK(pickup.ok);
    CHECK(pickup.item.source == rs::CargoSource::PREPLACED_SENSOR);

    // Attempt 1: Planner naively proposes 1.4 m/s because soup is TIME_CRITICAL -> REJECTED (max 0.4 m/s!)
    {
        rs::ActionPlan risky;
        risky.attempt          = 1;
        risky.target_id        = "table_3";
        risky.waypoints        = {{6.0, 6.0}};
        risky.target_speed_mps = 1.4;
        const auto res = sim.submit_action_plan(risky);
        CHECK(!res.approved);
        CHECK(has_violation(res, rs::GuardrailViolationCode::SPEED_EXCEEDS_CARGO_LIMIT));
        CHECK_NEAR(res.effective_max_speed_mps, 0.4, 1e-6);
        CHECK(sim.robot().status == rs::RobotStatus::IDLE); // Did not move!
    }

    // Target not reached check (when full-path arrival is explicitly required):
    // stops at x = 4.5 (distance 2.2 m from table_3 left edge at 6.7)
    {
        rs::ActionPlan short_plan;
        short_plan.attempt          = 2;
        short_plan.target_id        = "table_3";
        short_plan.waypoints        = {{4.5, 6.0}};
        short_plan.target_speed_mps = 0.4;
        const auto res_strict = rs::Guardrail::check_pre_flight(short_plan, sim.build_perception(), true);
        CHECK(!res_strict.approved);
        CHECK(has_violation(res_strict, rs::GuardrailViolationCode::TARGET_NOT_REACHED));

        // In default receding-horizon mode (~1 m step), an intermediate safe step IS approved!
        const auto res_horizon = rs::Guardrail::check_pre_flight(short_plan, sim.build_perception(), false);
        CHECK(res_horizon.approved);
    }

    // Attempt 2: Corrected speed 0.4 m/s & valid stopping point <= 1.0 m from table_3 edge (6.0 -> 0.7 m) -> APPROVED
    {
        rs::ActionPlan safe_plan;
        safe_plan.attempt          = 2;
        safe_plan.target_id        = "table_3";
        safe_plan.waypoints        = {{6.0, 6.0}};
        safe_plan.target_speed_mps = 0.4;
        const auto res = sim.submit_action_plan(safe_plan);
        CHECK(res.approved);
        CHECK(sim.robot().status == rs::RobotStatus::MOVING);
    }
}

void test_preflight_person_overrides_time_critical_speed() {
    rs::RestaurantSimulation sim;
    sim.set_robot_pose(2.0, 6.0);
    sim.set_persons_frozen(true);
    // Person at (4.0, 4.3) -> ~2.62 m from start, passes 1.7 m from path (2,6)->(6,6) (< 2.5 m, >= 1.0 m)
    sim.set_persons({rs::Person{"person_1", "Gast 1", 4.0, 4.3, 0.0, 0.0}});

    // Dynamic pickup of Steak (TIME_CRITICAL only -> 1.5 m/s without persons)
    const auto pickup = sim.execute_pickup("kitchen", "Steak", {rs::PhysicsTag::TIME_CRITICAL}, "table_3");
    CHECK(pickup.ok);
    CHECK(pickup.item.source == rs::CargoSource::SUPERVISOR_DYNAMIC);

    // Proposing 1.3 m/s must be rejected with SPEED_EXCEEDS_PERSON_LIMIT (0.5 m/s)
    rs::ActionPlan fast_plan;
    fast_plan.target_id        = "table_3";
    fast_plan.waypoints        = {{6.0, 6.0}};
    fast_plan.target_speed_mps = 1.3;
    const auto res = rs::Guardrail::check_pre_flight(fast_plan, sim.build_perception());
    CHECK(!res.approved);
    CHECK(has_violation(res, rs::GuardrailViolationCode::SPEED_EXCEEDS_PERSON_LIMIT));
    CHECK_NEAR(res.effective_max_speed_mps, 0.5, 1e-6);
}

void test_preflight_escape_after_shield_stop() {
    rs::RestaurantSimulation sim;
    sim.set_robot_pose(5.0, 6.0);
    sim.set_persons_frozen(true);
    // Person intruded to (5.8, 6.0) -> 0.8 m (< 1.0 m) to the right of robot
    sim.set_persons({rs::Person{"person_1", "Gast 1", 5.8, 6.0, 0.0, 0.0}});

    // Moving further right toward person -> REJECTED
    {
        rs::ActionPlan bad;
        bad.target_id        = "kitchen";
        bad.waypoints        = {{5.4, 6.0}, {2.5, 6.0}};
        bad.target_speed_mps = 0.5;
        const auto res = rs::Guardrail::check_pre_flight(bad, sim.build_perception());
        CHECK(!res.approved);
        CHECK(has_violation(res, rs::GuardrailViolationCode::PERSON_SAFETY_VIOLATION));
    }

    // Moving strictly away to the left into kitchen -> APPROVED
    {
        rs::ActionPlan escape;
        escape.target_id        = "kitchen";
        escape.waypoints        = {{2.5, 6.0}};
        escape.target_speed_mps = 0.5;
        const auto res = rs::Guardrail::check_pre_flight(escape, sim.build_perception());
        CHECK(res.approved);
    }
}

// =============================================================================
// 3. Runtime Safety Shield (20 Hz) Tests
// =============================================================================

void test_runtime_shield_throttle_and_estop() {
    rs::RestaurantSimulation sim;
    sim.set_persons({});
    sim.set_persons_frozen(true);
    sim.set_robot_pose(2.0, 6.0);

    // Load TIME_CRITICAL Steak -> approved at 1.5 m/s
    CHECK(sim.execute_pickup("kitchen", "Steak", {rs::PhysicsTag::TIME_CRITICAL}, "table_3").ok);

    rs::ActionPlan plan;
    plan.target_id        = "table_3";
    plan.waypoints        = {{6.0, 6.0}};
    plan.target_speed_mps = 1.5;
    CHECK(sim.submit_action_plan(plan).approved);

    // Step 1: No person nearby -> drives at full 1.5 m/s
    sim.step(rs::constants::SIM_DT);
    CHECK(sim.robot().status == rs::RobotStatus::MOVING);
    CHECK_NEAR(sim.robot().speed_mps, 1.5, 1e-6);

    // Step 2: Person appears at (3.2, 4.4) -> ~1.94 m from robot (< 2.5 m slowdown, >= 1.0 m from path y=6.0)
    // Runtime Shield MUST immediately throttle speed to 0.5 m/s!
    sim.set_persons({rs::Person{"person_1", "Gast 1", 3.2, 4.4, 0.0, 0.0}});
    sim.step(rs::constants::SIM_DT);
    CHECK(sim.robot().status == rs::RobotStatus::MOVING);
    CHECK_NEAR(sim.robot().speed_mps, 0.5, 1e-6);
    CHECK(!sim.has_pending_replan());

    // Step 3: Person steps in front of the planned path at (4.5, 5.5) (distance ~2.5 m from robot,
    // but only 0.5 m < 1.0 m from upcoming path segment -> blocks path!) -> EMERGENCY STOP + REPLAN!
    sim.set_persons({rs::Person{"person_1", "Gast 1", 4.5, 5.5, 0.0, 0.0}});
    sim.step(rs::constants::SIM_DT);
    CHECK(sim.robot().status == rs::RobotStatus::STOPPED_BY_SHIELD);
    CHECK_NEAR(sim.robot().speed_mps, 0.0, 1e-6);
    CHECK(sim.has_pending_replan());

    const auto trigger = sim.consume_replan_request();
    CHECK(trigger.has_value());
    CHECK(trigger->runtime_action == rs::RuntimeShieldAction::EMERGENCY_STOP_REPLAN);
    CHECK(!sim.has_pending_replan());
}

void test_runtime_shield_direct_1m_intrusion() {
    rs::RestaurantSimulation sim;
    sim.set_persons({});
    sim.set_persons_frozen(true);
    sim.set_robot_pose(2.0, 6.0);

    rs::ActionPlan plan;
    plan.target_id        = "table_3";
    plan.waypoints        = {{6.0, 6.0}};
    plan.target_speed_mps = 1.0;
    CHECK(sim.submit_action_plan(plan).approved);

    // Person jumps directly behind robot at 0.8 m (< 1.0 m safety circle)
    sim.set_persons({rs::Person{"person_1", "Gast 1", 1.2, 6.0, 0.0, 0.0}});
    sim.step(rs::constants::SIM_DT);

    CHECK(sim.robot().status == rs::RobotStatus::STOPPED_BY_SHIELD);
    CHECK_NEAR(sim.robot().speed_mps, 0.0, 1e-6);
    CHECK(sim.has_pending_replan());
}

// =============================================================================
// 4. Interaction Logic, Cargo Sensor, Memory, SERVICE & Distance Matrix Tests
// =============================================================================

void test_interaction_cargo_memory_and_service_dwell() {
    rs::RestaurantSimulation sim;
    sim.set_persons({});
    sim.set_persons_frozen(true);
    sim.set_robot_pose(2.0, 6.0);

    // Inside kitchen -> true; at table_3 -> false
    CHECK(sim.is_at_location("kitchen"));
    CHECK(!sim.is_at_location("table_3"));

    // Place pre-placed soup in kitchen and pickup both pre-placed soup & dynamic steak (multi-item tray!)
    sim.place_world_item("Heiße Suppe", "kitchen",
                         {rs::PhysicsTag::TIME_CRITICAL, rs::PhysicsTag::SPILL_SENSITIVE});
    const auto p1 = sim.execute_pickup("kitchen", "Suppe", {rs::PhysicsTag::STANDARD}, "table_3");
    CHECK(p1.ok);
    CHECK(p1.item.name == "Heiße Suppe");
    CHECK(p1.item.source == rs::CargoSource::PREPLACED_SENSOR);
    CHECK(sim.world_items().empty());

    const auto p2 = sim.execute_pickup("kitchen", "Steak", {rs::PhysicsTag::TIME_CRITICAL}, "table_1");
    CHECK(p2.ok);
    CHECK(p2.item.name == "Steak");
    CHECK(p2.item.source == rs::CargoSource::SUPERVISOR_DYNAMIC);
    CHECK(sim.memory().tray.size() == 2);

    // Drive to table_3 stopping at (6.0, 6.0) -> 0.7 m from left edge (6.7) <= 1.0 m
    rs::ActionPlan to_t3;
    to_t3.target_id        = "table_3";
    to_t3.waypoints        = {{6.0, 6.0}};
    to_t3.target_speed_mps = 0.4;
    CHECK(sim.submit_action_plan(to_t3).approved);

    // 4.0 m at 0.4 m/s = 10.0 s = 200 ticks at 20 Hz
    for (int tick = 0; tick < 210 && sim.robot().status == rs::RobotStatus::MOVING; ++tick) {
        sim.step(rs::constants::SIM_DT);
    }
    CHECK(sim.robot().status == rs::RobotStatus::IDLE);
    CHECK(sim.is_at_location("table_3"));

    // Deliver soup at table_3 -> Steak stays on tray!
    const auto del = sim.execute_deliver("table_3", "Heiße Suppe");
    CHECK(del.ok);
    CHECK(sim.memory().tray.size() == 1);
    CHECK(sim.memory().tray[0].name == "Steak");

    // Start SERVICE ("Tisch abwischen", 2.0 s) at table_3
    const auto svc = sim.start_service("table_3", "Tisch abwischen", 2.0);
    CHECK(svc.ok);
    CHECK(sim.robot().status == rs::RobotStatus::SERVICING);
    CHECK(sim.robot().active_service_label == "Tisch abwischen");

    // After 1.0 s (20 ticks) still SERVICING
    for (int i = 0; i < 20; ++i) sim.step(rs::constants::SIM_DT);
    CHECK(sim.robot().status == rs::RobotStatus::SERVICING);
    CHECK_NEAR(sim.robot().service_remaining_s, 1.0, 0.06);

    // After another 1.05 s (21 ticks) completed & recorded in memory history
    for (int i = 0; i < 21; ++i) sim.step(rs::constants::SIM_DT);
    CHECK(sim.robot().status == rs::RobotStatus::IDLE);
    CHECK(!sim.memory().history.empty());
    CHECK(sim.memory().history.back().action == rs::MissionActionType::SERVICE);
    CHECK(sim.memory().history.back().service_description == "Tisch abwischen");
}

void test_distance_matrix_optimization_geometry() {
    rs::RestaurantSimulation sim;
    sim.set_robot_pose(2.0, 6.0);

    const auto dm = sim.compute_distance_matrix();
    CHECK(dm.locations_order.size() == 7);
    CHECK_NEAR(dm.from_robot.at("kitchen"), 0.0, 1e-6);

    // Verify symmetry & routing geometry: 1 -> 3 -> 2 strictly shorter than 1 -> 2 -> 3
    const double d13 = dm.between_locations.at("table_1").at("table_3");
    const double d32 = dm.between_locations.at("table_3").at("table_2");
    const double d12 = dm.between_locations.at("table_1").at("table_2");
    const double d23 = dm.between_locations.at("table_2").at("table_3");

    CHECK_NEAR(d13, 4.00, 1e-6);
    CHECK_NEAR(d12, 5.50, 1e-6);
    CHECK_NEAR(d32, d23, 1e-6);
    CHECK(d13 + d32 < d12 + d23); // 10.80 m < 12.30 m
}

// =============================================================================
// 5. Scope-Guardrail (Anti-Chatbot) Deterministic Validation Tests
// =============================================================================

void test_scope_guardrail_anti_chatbot() {
    const auto map = rs::StaticMap::create_default();

    // 1. Off-topic math prompt ("Was ist 10 mal 10?") -> UNPLANNABLE / OFF_TOPIC
    {
        const nlohmann::json raw = {
            {"status", "UNPLANNABLE"},
            {"error_code", "OFF_TOPIC"},
            {"steps", nlohmann::json::array()}
        };
        const auto res = rs::validate_supervisor_json(raw, map, "Was ist 10 mal 10?");
        CHECK(!res.valid);
        CHECK(res.error_code == rs::MissionErrorCode::OFF_TOPIC);
        CHECK(!res.ui_message.empty());
        CHECK(res.ui_message.find("100") == std::string::npos);
    }

    // 2. Hallucinated unknown target ("table_99") -> rejected as INVALID_TARGET
    {
        const nlohmann::json raw = {
            {"status", "PLANNABLE"},
            {"error_code", "NONE"},
            {"steps", {{{"action", "GOTO"}, {"target_id", "table_99"}, {"priority", "NORMAL"}}}}
        };
        const auto res = rs::validate_supervisor_json(raw, map, "Fahr zu Tisch 99");
        CHECK(!res.valid);
        CHECK(res.error_code == rs::MissionErrorCode::INVALID_TARGET);
    }

    // 3. PLANNABLE with empty steps -> deterministically rejected
    {
        const nlohmann::json raw = {
            {"status", "PLANNABLE"},
            {"error_code", "NONE"},
            {"steps", nlohmann::json::array()}
        };
        const auto res = rs::validate_supervisor_json(raw, map, "???");
        CHECK(!res.valid);
        CHECK(res.error_code == rs::MissionErrorCode::UNINTELLIGIBLE);
    }

    // 4. Unknown enum ("CHAT") -> deterministically rejected (no silent enum fallback!)
    {
        const nlohmann::json raw = {
            {"status", "CHAT"},
            {"error_code", "NONE"},
            {"steps", nlohmann::json::array()}
        };
        const auto res = rs::validate_supervisor_json(raw, map, "Hallo");
        CHECK(!res.valid);
        CHECK(res.error_code == rs::MissionErrorCode::UNINTELLIGIBLE);
    }

    // 5. Valid dynamic item + SERVICE mission -> ACCEPTED
    {
        const nlohmann::json raw = {
            {"status", "PLANNABLE"},
            {"error_code", "NONE"},
            {"steps", {
                {{"action", "GOTO"}, {"target_id", "kitchen"}, {"priority", "HIGH"}},
                {{"action", "PICKUP"}, {"target_id", "kitchen"}, {"priority", "HIGH"},
                 {"item_name", "Eiskaffee"}, {"inferred_physics_tags", {"TIME_CRITICAL", "SPILL_SENSITIVE"}}},
                {{"action", "GOTO"}, {"target_id", "table_4"}, {"priority", "HIGH"}},
                {{"action", "DELIVER"}, {"target_id", "table_4"}, {"priority", "HIGH"}, {"item_name", "Eiskaffee"}},
                {{"action", "SERVICE"}, {"target_id", "table_4"}, {"priority", "LOW"},
                 {"service_description", "Tisch abwischen"}}
            }}
        };
        const auto res = rs::validate_supervisor_json(raw, map, "Bring den Eiskaffee zu Tisch 4");
        CHECK(res.valid);
        CHECK(res.plan.has_value());
        CHECK(res.plan->steps.size() == 5);
        CHECK(res.plan->steps[1].item_name == "Eiskaffee");
        CHECK(res.plan->steps[1].inferred_physics_tags.size() == 2);
        CHECK_NEAR(res.plan->steps[4].dwell_time_s, 2.0, 1e-6);
    }
}

} // namespace

int main() {
    run_test("Speed Limit Precedence & All Conflict Cases", test_speed_limit_precedence_all_conflicts);
    run_test("Pre-Flight: Wall & Table Collisions", test_preflight_wall_and_table_collisions);
    run_test("Pre-Flight: Person Safety Radius & Non-Omniscience (5.5m)", test_preflight_person_safety_and_non_omniscience);
    run_test("Pre-Flight: Cargo Speed Conflicts & Target Reachability", test_preflight_speed_conflicts_and_target_check);
    run_test("Pre-Flight: Person Proximity Overrides TIME_CRITICAL", test_preflight_person_overrides_time_critical_speed);
    run_test("Pre-Flight: Safe Escape After Shield E-Stop", test_preflight_escape_after_shield_stop);
    run_test("Runtime Safety Shield (20 Hz): Throttle & Path-Block E-Stop", test_runtime_shield_throttle_and_estop);
    run_test("Runtime Safety Shield (20 Hz): Direct 1.0m Intrusion E-Stop", test_runtime_shield_direct_1m_intrusion);
    run_test("Simulation: Interaction, Cargo Sensor, Memory & SERVICE (2s)", test_interaction_cargo_memory_and_service_dwell);
    run_test("Simulation: Automatic Distance Matrix Geometry", test_distance_matrix_optimization_geometry);
    run_test("Scope-Guardrail: Anti-Chatbot & Strict Schema Validation", test_scope_guardrail_anti_chatbot);

    std::cout << "\nSummary: " << g_passed << " passed, " << g_failed << " failed.\n";
    return g_failed == 0 ? 0 : 1;
}
