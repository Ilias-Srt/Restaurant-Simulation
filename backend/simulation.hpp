#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include "guardrail.hpp"
#include "types.hpp"

namespace rs {

struct PickupResult {
    bool        ok                           = false;
    std::string error;
    CargoItem   item;
    bool        discovered_non_standard_tags = false;
};

struct ActionResult {
    bool        ok = false;
    std::string error;
};

// Core 20 Hz restaurant world simulation, non-omniscient perception builder,
// cargo/tray sensor, robot memory, automatic distance matrix, and Runtime Safety Shield host.
class RestaurantSimulation {
public:
    explicit RestaurantSimulation(std::uint32_t rng_seed = 42);

    // --- Simulation Lifecycle ---

    // Resets robot pose, persons, active plans/missions, and optionally memory / placed items.
    void reset(bool clear_items = false, bool clear_memory = true);

    // Advances simulation by dt seconds (default 0.05 s = 20 Hz).
    void step(double dt = constants::SIM_DT);

    void set_paused(bool paused) { paused_ = paused; }
    [[nodiscard]] bool is_paused() const { return paused_; }
    [[nodiscard]] double sim_time_s() const { return sim_time_s_; }

    // --- Map, Perception, Distance Matrix & State Snapshot ---

    [[nodiscard]] const StaticMap& static_map() const { return map_; }
    [[nodiscard]] const RobotState& robot() const { return robot_; }
    [[nodiscard]] const RobotMemory& memory() const { return memory_; }

    // Computes automatic distance matrix (robot -> all locations & pairwise between locations).
    [[nodiscard]] DistanceMatrix compute_distance_matrix(bool include_between_locations = true) const;

    // Builds strictly non-omniscient WorldPerception (only persons <= 5.5 m, no hidden item tags).
    [[nodiscard]] WorldPerception build_perception(bool include_between_locations = true) const;

    // Builds complete snapshot for the 3D frontend (GET /api/state).
    [[nodiscard]] SimulationSnapshot build_snapshot() const;

    // --- Interaction Logic ---

    // True iff robot is halted (<= 0.05 m/s) and inside kitchen OR <= 1.0 m from table edge.
    [[nodiscard]] bool is_at_location(std::string_view location_id) const;

    // Computes a collision-free approach point inside kitchen or <= 1.0 m from table edge.
    [[nodiscard]] std::optional<Vec2> compute_interaction_point(
        std::string_view location_id,
        const Vec2& from_pos) const;

    // --- Plan Execution & Guardrail Gate ---

    // Runs Stage 1 Pre-Flight Guardrail. Starts motion ONLY if APPROVED; logs & rejects otherwise.
    GuardrailResult submit_action_plan(ActionPlan plan);

    // Immediately stops robot and cancels active movement/service/mission.
    void cancel_active_mission(const std::string& reason = "Mission abgebrochen.");

    // Checks whether Stage 2 Runtime Safety Shield requested dynamic re-planning.
    [[nodiscard]] bool has_pending_replan() const { return replan_requested_; }
    [[nodiscard]] std::optional<GuardrailResult> consume_replan_request();

    // --- Cargo / Tray Sensor, Delivery & Service Actions ---

    // Executes PICKUP at location_id: picks up matching pre-placed item (reading its true
    // physical sensor tags) OR spawns a dynamic item using Supervisor-inferred tags.
    PickupResult execute_pickup(
        std::string_view location_id,
        const std::string& requested_item_name,
        const std::vector<PhysicsTag>& supervisor_inferred_tags = {PhysicsTag::STANDARD},
        const std::string& destination_id = "");

    // Executes DELIVER at location_id: removes matching item from tray and records memory.
    ActionResult execute_deliver(
        std::string_view location_id,
        const std::string& item_name);

    // Starts a SERVICE action at location_id (robot enters SERVICING for dwell_time_s, default 2.0 s).
    ActionResult start_service(
        std::string_view location_id,
        const std::string& service_description,
        double dwell_time_s = constants::DEFAULT_SERVICE_DWELL_S);

    // --- World Item Placement (Test-Setup API) ---

    CargoItem place_world_item(
        const std::string& name,
        const std::string& location_id,
        std::vector<PhysicsTag> physics_tags);

    bool remove_world_item(std::string_view item_id);
    void clear_world_items();
    [[nodiscard]] const std::vector<CargoItem>& world_items() const { return world_items_; }

    // --- Mission, Config & Logging State Accessors (for Phase 3/4 Orchestrator) ---

    void set_active_mission(std::optional<MissionPlan> mission, int current_step_index = 0);
    void set_current_step_index(int index) { current_step_index_ = index; }
    [[nodiscard]] const std::optional<MissionPlan>& active_mission() const { return active_mission_; }
    [[nodiscard]] int current_step_index() const { return current_step_index_; }
    [[nodiscard]] const std::optional<ActionPlan>& active_plan() const { return active_plan_; }

    void set_robot_status(RobotStatus status) { robot_.status = status; }
    void set_rejection_banner(const std::string& banner) { last_rejection_banner_ = banner; }

    void set_llm_config(const LlmConfig& cfg) { llm_config_ = cfg; }
    [[nodiscard]] const LlmConfig& llm_config() const { return llm_config_; }

    std::uint64_t add_log(
        LogCategory category,
        LogSeverity severity,
        const std::string& title,
        const std::string& message,
        nlohmann::json details = nlohmann::json::object());

    [[nodiscard]] std::vector<LogEvent> get_logs_since(
        std::uint64_t since_id,
        std::size_t limit = 100) const;

    // --- Deterministic Test / Demo Helpers ---

    void set_robot_pose(double x, double y, double yaw_rad = 0.0);
    void set_persons(const std::vector<Person>& persons);
    void set_persons_frozen(bool frozen) { persons_frozen_ = frozen; }
    [[nodiscard]] std::vector<Person> all_persons() const;

private:
    struct MovingPerson {
        Person            state;
        std::vector<Vec2> patrol_points;
        std::size_t       patrol_idx        = 0;
        double            cruise_speed_mps  = 0.65;
        double            wait_remaining_s  = 0.0;
        bool              was_visible       = false;
    };

    void init_default_persons();
    void init_static_distance_cache();
    void update_persons(double dt);
    void refresh_person_sensors(bool emit_logs);
    Vec2 sample_free_person_waypoint();
    [[nodiscard]] bool is_point_free_for_person(const Vec2& p) const;
    [[nodiscard]] std::string current_wall_time_str() const;
    [[nodiscard]] std::string format_tags(const std::vector<PhysicsTag>& tags) const;

    StaticMap                                             map_;
    std::vector<std::string>                              cached_locations_order_;
    std::map<std::string, std::map<std::string, double>>  cached_between_locations_;
    RobotState                                            robot_;
    std::vector<MovingPerson> persons_;
    std::vector<CargoItem>    world_items_;
    RobotMemory               memory_;

    double       sim_time_s_     = 0.0;
    bool         paused_         = false;
    bool         persons_frozen_ = false;
    std::mt19937 rng_;

    // Active execution & guardrail state
    std::optional<MissionPlan>     active_mission_;
    int                            current_step_index_        = -1;
    std::optional<ActionPlan>      active_plan_;
    std::size_t                    current_waypoint_idx_      = 0;
    std::optional<ActionPlan>      last_rejected_plan_;
    double                         last_rejected_at_sim_time_ = -1.0;
    std::optional<GuardrailResult> last_guardrail_;
    std::string                    last_rejection_banner_;

    bool                           currently_throttled_       = false;
    bool                           replan_requested_          = false;
    std::optional<GuardrailResult> replan_trigger_guardrail_;
    std::string                    active_service_location_;

    LlmConfig                      llm_config_;
    std::vector<LogEvent>          logs_;
    std::uint64_t                  next_log_id_               = 1;
    std::uint64_t                  next_item_id_              = 1;
};

} // namespace rs
