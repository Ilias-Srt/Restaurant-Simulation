#include "simulation.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <limits>
#include <sstream>

namespace rs {

namespace {

constexpr double kEps             = 1e-6;
constexpr std::size_t kMaxLogSize = 500;

double round2(double v) {
    return std::round(v * 100.0) / 100.0;
}

std::string fmt2(double v) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << v;
    return oss.str();
}

// Lowercases ASCII and folds German uppercase UTF-8 umlauts (Ä/Ö/Ü -> ä/ö/ü)
std::string normalize_german(std::string_view input) {
    std::string out;
    out.reserve(input.size());
    for (std::size_t i = 0; i < input.size(); ++i) {
        const auto c = static_cast<unsigned char>(input[i]);
        if (c == 0xC3 && i + 1 < input.size()) {
            const auto next = static_cast<unsigned char>(input[i + 1]);
            if (next == 0x84) { out.push_back(static_cast<char>(0xC3)); out.push_back(static_cast<char>(0xA4)); ++i; continue; } // Ä -> ä
            if (next == 0x96) { out.push_back(static_cast<char>(0xC3)); out.push_back(static_cast<char>(0xB6)); ++i; continue; } // Ö -> ö
            if (next == 0x9C) { out.push_back(static_cast<char>(0xC3)); out.push_back(static_cast<char>(0xBC)); ++i; continue; } // Ü -> ü
        }
        out.push_back(static_cast<char>(std::tolower(c)));
    }
    return detail::trim_copy(out);
}

bool is_generic_item_placeholder(const std::string& norm) {
    static const std::array<std::string_view, 9> kGeneric = {
        "", "essen", "bestellung", "gericht", "ladung", "item", "getränk", "getraenk", "geschirr"
    };
    return std::find(kGeneric.begin(), kGeneric.end(), norm) != kGeneric.end();
}

} // namespace

// =============================================================================
// Construction & Lifecycle
// =============================================================================

RestaurantSimulation::RestaurantSimulation(std::uint32_t rng_seed)
    : map_(StaticMap::create_default()),
      rng_(rng_seed)
{
    init_static_distance_cache();
    reset(true, true);
}

void RestaurantSimulation::init_static_distance_cache() {
    cached_locations_order_ = map_.all_location_ids();
    cached_between_locations_.clear();
    for (const auto& a : cached_locations_order_) {
        const auto ca = map_.location_center(a);
        for (const auto& b : cached_locations_order_) {
            if (a == b) {
                cached_between_locations_[a][b] = 0.0;
            } else {
                const auto cb = map_.location_center(b);
                cached_between_locations_[a][b] = (ca && cb) ? round2(ca->distance_to(*cb)) : 0.0;
            }
        }
    }
}

void RestaurantSimulation::reset(bool clear_items, bool clear_memory) {
    sim_time_s_                = 0.0;
    paused_                    = false;
    active_mission_.reset();
    current_step_index_        = -1;
    active_plan_.reset();
    current_waypoint_idx_      = 0;
    last_rejected_plan_.reset();
    last_rejected_at_sim_time_ = -1.0;
    last_guardrail_.reset();
    last_rejection_banner_.clear();
    currently_throttled_       = false;
    replan_requested_          = false;
    replan_trigger_guardrail_.reset();
    active_service_location_.clear();

    robot_               = RobotState{};
    robot_.x             = 2.0; // Start inside kitchen zone
    robot_.y             = 6.0;
    robot_.yaw_rad       = 0.0;
    robot_.speed_mps     = 0.0;
    robot_.radius        = constants::ROBOT_RADIUS;
    robot_.sensor_radius = constants::SENSOR_RADIUS;
    robot_.status        = RobotStatus::IDLE;

    if (clear_items) {
        world_items_.clear();
    }
    if (clear_memory) {
        memory_.tray.clear();
        memory_.history.clear();
    }

    init_default_persons();
    refresh_person_sensors(false);
}

void RestaurantSimulation::init_default_persons() {
    persons_.clear();

    // 2 calm moving persons roaming freely across the ENTIRE 16 m x 12 m restaurant floor
    // (including top-left, bottom-left, outer edges and wide walkways – not clustered in center aisles)
    MovingPerson p1;
    p1.state            = Person{"person_1", "Gast 1", 14.8, 1.4, 0.0, 0.0, constants::PERSON_RADIUS, constants::PERSON_MIN_SAFETY_DIST, false, 0.0};
    p1.cruise_speed_mps = 0.38;
    p1.patrol_points    = {{14.8, 10.8}, {10.2, 10.9}, {1.6, 10.6}, {5.2, 8.2}, {10.2, 1.1}, {14.8, 1.4}};
    persons_.push_back(std::move(p1));

    MovingPerson p2;
    p2.state            = Person{"person_2", "Gast 2", 2.0, 10.6, 0.0, 0.0, constants::PERSON_RADIUS, constants::PERSON_MIN_SAFETY_DIST, false, 0.0};
    p2.cruise_speed_mps = 0.34;
    p2.patrol_points    = {{1.6, 1.4}, {5.2, 1.2}, {10.2, 4.0}, {14.8, 4.0}, {14.8, 10.6}, {2.0, 10.6}};
    persons_.push_back(std::move(p2));
}

// =============================================================================
// 20 Hz Simulation Tick
// =============================================================================

void RestaurantSimulation::step(double dt) {
    if (paused_ || dt <= 0.0) {
        return;
    }

    sim_time_s_ += dt;

    // 1. Advance moving persons
    if (!persons_frozen_) {
        update_persons(dt);
    }

    // 2. Refresh non-omniscient 5.5 m person sensor
    refresh_person_sensors(true);

    // 3. Handle SERVICE dwell timer
    if (robot_.status == RobotStatus::SERVICING) {
        robot_.speed_mps           = 0.0;
        robot_.service_remaining_s = std::max(0.0, robot_.service_remaining_s - dt);
        if (robot_.service_remaining_s <= kEps) {
            const std::string completed_label = robot_.active_service_label;
            const std::string completed_loc   = active_service_location_;

            MemoryEntry entry;
            entry.sim_time_s          = round2(sim_time_s_);
            entry.timestamp           = current_wall_time_str();
            entry.action              = MissionActionType::SERVICE;
            entry.location_id         = completed_loc;
            entry.service_description = completed_label;
            entry.outcome             = MemoryOutcome::COMPLETED;
            entry.note                = "Service abgeschlossen: " + completed_label;
            memory_.history.push_back(std::move(entry));

            add_log(
                LogCategory::EXECUTION,
                LogSeverity::SUCCESS,
                "SERVICE abgeschlossen",
                "'" + completed_label + "' an '" + completed_loc + "' erledigt.");

            robot_.active_service_label.clear();
            robot_.service_remaining_s = 0.0;
            active_service_location_.clear();
            robot_.status = RobotStatus::IDLE;
        }
        return;
    }

    // 4. Handle active waypoint motion guarded by Stage 2 Runtime Safety Shield (20 Hz)
    if (robot_.status == RobotStatus::MOVING && active_plan_ &&
        current_waypoint_idx_ < active_plan_->waypoints.size())
    {
        const WorldPerception perception = build_perception();
        const GuardrailResult shield     = Guardrail::evaluate_runtime_shield(
            perception,
            active_plan_,
            current_waypoint_idx_);

        if (shield.runtime_action == RuntimeShieldAction::EMERGENCY_STOP_REPLAN) {
            robot_.speed_mps          = 0.0;
            robot_.status             = RobotStatus::STOPPED_BY_SHIELD;
            last_guardrail_           = shield;
            currently_throttled_      = false;
            replan_requested_         = true;
            replan_trigger_guardrail_ = shield;

            std::string msg = shield.violations.empty()
                ? "Sofort-Stopp durch Runtime Safety Shield."
                : shield.violations.front().message;

            add_log(
                LogCategory::RUNTIME_SHIELD,
                LogSeverity::ERROR,
                "Runtime Safety Shield: SOFORT-STOPP",
                msg,
                nlohmann::json{
                    {"runtime_action", shield.runtime_action},
                    {"limiting_factor", shield.limiting_factor},
                    {"violations", shield.violations}
                });
            return;
        }

        const double commanded_speed = std::min(
            active_plan_->target_speed_mps,
            shield.effective_max_speed_mps);

        if (shield.runtime_action == RuntimeShieldAction::THROTTLE_SPEED) {
            if (!currently_throttled_) {
                currently_throttled_ = true;
                last_guardrail_      = shield;
                add_log(
                    LogCategory::RUNTIME_SHIELD,
                    LogSeverity::WARNING,
                    "Runtime Safety Shield: Tempo gedrosselt",
                    "Geschwindigkeit live auf " + fmt2(commanded_speed) +
                        " m/s begrenzt (Faktor: " + shield.limiting_factor + ").",
                    nlohmann::json{
                        {"effective_max_speed_mps", commanded_speed},
                        {"limiting_factor", shield.limiting_factor}
                    });
            }
        } else {
            currently_throttled_ = false;
        }

        // Advance along remaining waypoints using commanded_speed
        double remaining_dist = commanded_speed * dt;
        robot_.speed_mps      = commanded_speed;

        while (remaining_dist > kEps && current_waypoint_idx_ < active_plan_->waypoints.size()) {
            const Vec2 target = active_plan_->waypoints[current_waypoint_idx_];
            const Vec2 pos    = robot_.position();
            const Vec2 diff   = target - pos;
            const double dist = diff.length();

            if (dist <= 0.02 || dist <= remaining_dist) {
                if (dist > kEps) {
                    robot_.yaw_rad = std::atan2(diff.y, diff.x);
                }
                robot_.x        = target.x;
                robot_.y        = target.y;
                remaining_dist -= dist;
                ++current_waypoint_idx_;
            } else {
                const double inv = remaining_dist / dist;
                robot_.x        += diff.x * inv;
                robot_.y        += diff.y * inv;
                robot_.yaw_rad   = std::atan2(diff.y, diff.x);
                remaining_dist   = 0.0;
            }
        }

        // Check if current local plan segment finished
        if (current_waypoint_idx_ >= active_plan_->waypoints.size()) {
            robot_.speed_mps     = 0.0;
            robot_.status        = RobotStatus::IDLE;
            active_plan_->status = ActionPlanStatus::COMPLETED;
            currently_throttled_ = false;

            // Record final GOTO completion in memory only once the target itself is actually reached
            const std::string target_loc = active_plan_->target_id;
            if (!target_loc.empty() && is_at_location(target_loc)) {
                MemoryEntry entry;
                entry.sim_time_s  = round2(sim_time_s_);
                entry.timestamp   = current_wall_time_str();
                entry.action      = MissionActionType::GOTO;
                entry.location_id = target_loc;
                entry.outcome     = MemoryOutcome::COMPLETED;
                entry.note        = "Ziel '" + target_loc + "' erreicht.";
                memory_.history.push_back(std::move(entry));

                add_log(
                    LogCategory::EXECUTION,
                    LogSeverity::SUCCESS,
                    "Ziel erreicht",
                    "Roboter hat '" + target_loc + "' sicher erreicht.");
            }
        }
    }
}

void RestaurantSimulation::update_persons(double dt) {
    std::uniform_real_distribution<double> pause_dist(0.6, 1.4);
    std::uniform_real_distribution<double> rand_chance(0.0, 1.0);

    for (auto& mp : persons_) {
        if (mp.wait_remaining_s > 0.0) {
            mp.wait_remaining_s = std::max(0.0, mp.wait_remaining_s - dt);
            mp.state.vx         = 0.0;
            mp.state.vy         = 0.0;
            continue;
        }

        if (mp.patrol_points.empty()) {
            mp.patrol_points.push_back(sample_free_person_waypoint());
            mp.patrol_idx = 0;
        }

        const Vec2 target = mp.patrol_points[mp.patrol_idx];
        const Vec2 pos    = mp.state.position();
        const Vec2 diff   = target - pos;
        const double dist = diff.length();

        if (dist <= 0.12) {
            mp.state.vx         = 0.0;
            mp.state.vy         = 0.0;
            mp.wait_remaining_s = pause_dist(rng_);

            // Mix deterministic aisle patrol with occasional random free-space waypoints
            if (rand_chance(rng_) < 0.35) {
                mp.patrol_points[mp.patrol_idx] = sample_free_person_waypoint();
            }
            mp.patrol_idx = (mp.patrol_idx + 1) % mp.patrol_points.size();
            continue;
        }

        const double step_d = std::min(dist, mp.cruise_speed_mps * dt);
        const Vec2 dir{diff.x / dist, diff.y / dist};
        const Vec2 candidate{pos.x + dir.x * step_d, pos.y + dir.y * step_d};

        if (is_point_free_for_person(candidate)) {
            mp.state.x  = candidate.x;
            mp.state.y  = candidate.y;
            mp.state.vx = dir.x * mp.cruise_speed_mps;
            mp.state.vy = dir.y * mp.cruise_speed_mps;
        } else {
            // Re-pick an unobstructed waypoint if blocked by a table
            mp.state.vx                     = 0.0;
            mp.state.vy                     = 0.0;
            mp.patrol_points[mp.patrol_idx] = sample_free_person_waypoint();
        }
    }
}

void RestaurantSimulation::refresh_person_sensors(bool emit_logs) {
    const Vec2 r_pos = robot_.position();
    for (auto& mp : persons_) {
        const double d            = r_pos.distance_to(mp.state.position());
        const bool   visible_now  = (d <= robot_.sensor_radius + kEps);
        mp.state.distance_to_robot = round2(d);
        mp.state.visible_to_robot  = visible_now;

        if (emit_logs && visible_now && !mp.was_visible) {
            add_log(
                LogCategory::SENSOR_EVENT,
                LogSeverity::INFO,
                "Umgebungssensor: Person erkannt",
                mp.state.label + " ('" + mp.state.id + "') im " +
                    fmt2(robot_.sensor_radius) + " m-Sensorradius erkannt (Abstand " +
                    fmt2(d) + " m).",
                nlohmann::json{{"person_id", mp.state.id}, {"distance_m", round2(d)}});
        }
        mp.was_visible = visible_now;
    }
}

bool RestaurantSimulation::is_point_free_for_person(const Vec2& p) const {
    const double margin = constants::PERSON_RADIUS + 0.15;
    if (Guardrail::point_to_wall_clearance(p, map_.world_width, map_.world_height) < margin) {
        return false;
    }
    // Keep guests out of the kitchen zone
    if (map_.kitchen.distance_to_edge(p) < margin) {
        return false;
    }
    for (const auto& t : map_.tables) {
        if (t.distance_to_edge(p) < margin) {
            return false;
        }
    }
    return true;
}

Vec2 RestaurantSimulation::sample_free_person_waypoint() {
    // Roam freely across the ENTIRE 16 m x 12 m restaurant floor (including outer edges & corners)
    std::uniform_real_distribution<double> x_dist(0.8, map_.world_width - 0.8);
    std::uniform_real_distribution<double> y_dist(0.8, map_.world_height - 0.8);

    for (int tries = 0; tries < 60; ++tries) {
        const Vec2 candidate{x_dist(rng_), y_dist(rng_)};
        if (is_point_free_for_person(candidate)) {
            return candidate;
        }
    }
    return Vec2{14.8, 1.4};
}

// =============================================================================
// Distance Matrix, Non-Omniscient Perception & Snapshot
// =============================================================================

DistanceMatrix RestaurantSimulation::compute_distance_matrix(bool include_between_locations) const {
    DistanceMatrix dm;
    dm.locations_order = cached_locations_order_;

    const Vec2 r_pos = robot_.position();

    for (const auto& id : dm.locations_order) {
        double dist_from_robot = 0.0;
        if (id == map_.kitchen.id) {
            dist_from_robot = map_.kitchen.distance_to_edge(r_pos);
        } else if (const Table* t = map_.find_table(id)) {
            dist_from_robot = t->distance_to_edge(r_pos);
        }
        dm.from_robot[id] = round2(dist_from_robot);
    }

    if (include_between_locations) {
        dm.between_locations = cached_between_locations_;
    }

    return dm;
}

WorldPerception RestaurantSimulation::build_perception(bool include_between_locations) const {
    WorldPerception p;
    p.sim_time_s      = round2(sim_time_s_);
    p.robot           = robot_;
    p.static_map      = map_;
    p.memory          = memory_;
    p.distance_matrix = compute_distance_matrix(include_between_locations);

    double min_visible_dist = std::numeric_limits<double>::infinity();
    for (const auto& mp : persons_) {
        if (mp.state.visible_to_robot) {
            p.visible_persons.push_back(mp.state);
            min_visible_dist = std::min(min_visible_dist, robot_.position().distance_to(mp.state.position()));
        }
    }

    const SpeedLimitInfo speed_info = Guardrail::compute_effective_speed_limit(
        memory_.tray,
        min_visible_dist);
    p.effective_max_speed_mps = speed_info.effective_max_speed_mps;
    p.speed_limiting_factor   = speed_info.limiting_factor;
    return p;
}

SimulationSnapshot RestaurantSimulation::build_snapshot() const {
    SimulationSnapshot snap;
    snap.sim_time_s                = round2(sim_time_s_);
    snap.sim_paused                = paused_;
    // Omit static 7x7 between_locations from high-frequency UI snapshots for minimal serialization latency
    snap.perception                = build_perception(false);
    snap.all_persons               = all_persons();
    snap.world_items               = world_items_;
    snap.active_mission            = active_mission_;
    snap.current_step_index        = current_step_index_;
    snap.active_plan               = active_plan_;
    snap.last_rejected_plan        = last_rejected_plan_;
    snap.last_rejected_at_sim_time = last_rejected_at_sim_time_;
    snap.last_guardrail            = last_guardrail_;
    snap.last_rejection_banner     = last_rejection_banner_;
    snap.llm_config                = llm_config_;
    return snap;
}

// =============================================================================
// Interaction Logic
// =============================================================================

bool RestaurantSimulation::is_at_location(std::string_view location_id) const {
    if (robot_.speed_mps > constants::STOPPED_SPEED_EPS + kEps) {
        return false;
    }

    const Vec2 pos = robot_.position();
    if (location_id == map_.kitchen.id) {
        return map_.kitchen.contains(pos);
    }
    if (const Table* table = map_.find_table(location_id)) {
        return table->distance_to_edge(pos) <= constants::TABLE_INTERACT_DIST + kEps;
    }
    return false;
}

std::optional<Vec2> RestaurantSimulation::compute_interaction_point(
    std::string_view location_id,
    const Vec2& from_pos) const
{
    if (location_id == map_.kitchen.id) {
        // Stay comfortably inside kitchen zone with wall clearance
        const double x = std::clamp(from_pos.x, map_.kitchen.min_x() + 0.8, map_.kitchen.max_x() - 0.5);
        const double y = std::clamp(from_pos.y, map_.kitchen.min_y() + 0.5, map_.kitchen.max_y() - 0.5);
        return Vec2{x, y};
    }

    const Table* table = map_.find_table(location_id);
    if (!table) {
        return std::nullopt;
    }

    // 4 clean candidate stopping points at 0.70 m outside each table side (strictly within <= 1.0 m)
    constexpr double kStandOff = 0.70;
    const std::array<Vec2, 4> candidates = {
        Vec2{table->min_x() - kStandOff, table->y}, // left side
        Vec2{table->max_x() + kStandOff, table->y}, // right side
        Vec2{table->x, table->min_y() - kStandOff}, // top side
        Vec2{table->x, table->max_y() + kStandOff}  // bottom side
    };

    std::optional<Vec2> best;
    double best_dist = std::numeric_limits<double>::infinity();

    for (const auto& c : candidates) {
        if (Guardrail::point_to_wall_clearance(c, map_.world_width, map_.world_height) < robot_.radius + 0.1) {
            continue;
        }
        bool overlaps_other_table = false;
        for (const auto& other : map_.tables) {
            if (other.distance_to_edge(c) < robot_.radius + 0.05) {
                overlaps_other_table = true;
                break;
            }
        }
        if (overlaps_other_table) continue;

        const double d = from_pos.distance_to(c);
        if (d < best_dist) {
            best_dist = d;
            best      = c;
        }
    }
    return best;
}

// =============================================================================
// Plan Execution & Pre-Flight Guardrail Gate
// =============================================================================

GuardrailResult RestaurantSimulation::submit_action_plan(ActionPlan plan) {
    const WorldPerception perception = build_perception();
    const GuardrailResult check      = Guardrail::check_pre_flight(plan, perception);
    last_guardrail_                  = check;

    if (!check.approved) {
        plan.status                = ActionPlanStatus::REJECTED;
        last_rejected_plan_        = plan;
        last_rejected_at_sim_time_ = round2(sim_time_s_);

        std::string summary;
        nlohmann::json codes = nlohmann::json::array();
        for (std::size_t i = 0; i < check.violations.size(); ++i) {
            if (i > 0) summary += " | ";
            summary += check.violations[i].message;
            codes.push_back(check.violations[i].code);
        }

        add_log(
            LogCategory::GUARDRAIL_REJECTED,
            LogSeverity::ERROR,
            "Pre-Flight Guardrail: ABGELEHNT (Versuch " + std::to_string(plan.attempt) + "/" +
                std::to_string(llm_config_.max_planning_retries) + ")",
            summary,
            nlohmann::json{
                {"attempt", plan.attempt},
                {"effective_max_speed_mps", check.effective_max_speed_mps},
                {"limiting_factor", check.limiting_factor},
                {"violation_codes", codes}
            });
        return check;
    }

    plan.status           = ActionPlanStatus::EXECUTING;
    active_plan_          = std::move(plan);
    current_waypoint_idx_ = 0;
    robot_.status         = RobotStatus::MOVING;
    currently_throttled_  = false;
    replan_requested_     = false;
    replan_trigger_guardrail_.reset();

    add_log(
        LogCategory::GUARDRAIL_APPROVED,
        LogSeverity::SUCCESS,
        "Pre-Flight Guardrail: FREIGEGEBEN (Versuch " + std::to_string(active_plan_->attempt) + "/" +
            std::to_string(llm_config_.max_planning_retries) + ")",
        "Plan zu '" + active_plan_->target_id + "' freigegeben (" +
            std::to_string(active_plan_->waypoints.size()) + " Wegpunkte, Tempo " +
            fmt2(active_plan_->target_speed_mps) + " m/s, Limit: " +
            fmt2(check.effective_max_speed_mps) + " m/s durch " + check.limiting_factor + ").",
        nlohmann::json{
            {"attempt", active_plan_->attempt},
            {"target_id", active_plan_->target_id},
            {"target_speed_mps", active_plan_->target_speed_mps},
            {"effective_max_speed_mps", check.effective_max_speed_mps},
            {"limiting_factor", check.limiting_factor}
        });

    return check;
}

void RestaurantSimulation::cancel_active_mission(const std::string& reason) {
    robot_.speed_mps           = 0.0;
    robot_.status              = RobotStatus::IDLE;
    robot_.active_service_label.clear();
    robot_.service_remaining_s = 0.0;
    active_service_location_.clear();
    currently_throttled_       = false;
    replan_requested_          = false;
    replan_trigger_guardrail_.reset();

    if (active_plan_) {
        active_plan_->status = ActionPlanStatus::ABORTED;
        active_plan_.reset();
    }
    if (active_mission_) {
        for (auto& st : active_mission_->steps) {
            if (st.state == StepState::PENDING || st.state == StepState::IN_PROGRESS) {
                st.state = StepState::CANCELLED;
            }
        }
        active_mission_.reset();
    }
    current_step_index_ = -1;

    add_log(LogCategory::SYSTEM, LogSeverity::WARNING, "Mission abgebrochen", reason);
}

std::optional<GuardrailResult> RestaurantSimulation::consume_replan_request() {
    if (!replan_requested_) {
        return std::nullopt;
    }
    replan_requested_ = false;
    auto trigger      = std::move(replan_trigger_guardrail_);
    replan_trigger_guardrail_.reset();
    return trigger;
}

// =============================================================================
// Cargo Sensor (PICKUP), DELIVER & SERVICE Actions
// =============================================================================

PickupResult RestaurantSimulation::execute_pickup(
    std::string_view location_id,
    const std::string& requested_item_name,
    const std::vector<PhysicsTag>& supervisor_inferred_tags,
    const std::string& destination_id)
{
    PickupResult res;

    if (!map_.is_valid_location_id(location_id)) {
        res.error = "Ungültige Ziel-ID '" + std::string(location_id) + "' für PICKUP.";
        return res;
    }
    if (!is_at_location(location_id)) {
        res.error = "Roboter befindet sich nicht an '" + std::string(location_id) +
                    "' (oder steht noch nicht still).";
        return res;
    }

    const std::string norm_req = normalize_german(requested_item_name);

    // Search pre-placed world_items at location_id:
    //   1. Exact case-insensitive match
    //   2. Substring case-insensitive match (either direction)
    //   3. First item at location if requested_item_name is empty/generic
    auto find_preplaced = [&]() -> std::optional<std::size_t> {
        for (std::size_t i = 0; i < world_items_.size(); ++i) {
            if (world_items_[i].origin != location_id) continue;
            if (!norm_req.empty() && normalize_german(world_items_[i].name) == norm_req) {
                return i;
            }
        }
        if (!norm_req.empty()) {
            for (std::size_t i = 0; i < world_items_.size(); ++i) {
                if (world_items_[i].origin != location_id) continue;
                const std::string norm_world = normalize_german(world_items_[i].name);
                if (norm_world.find(norm_req) != std::string::npos ||
                    norm_req.find(norm_world) != std::string::npos) {
                    return i;
                }
            }
        }
        if (is_generic_item_placeholder(norm_req)) {
            for (std::size_t i = 0; i < world_items_.size(); ++i) {
                if (world_items_[i].origin == location_id) {
                    return i;
                }
            }
        }
        return std::nullopt;
    };

    CargoItem picked;
    if (const auto idx = find_preplaced()) {
        picked                      = std::move(world_items_[*idx]);
        world_items_.erase(world_items_.begin() + static_cast<std::ptrdiff_t>(*idx));
        picked.source               = CargoSource::PREPLACED_SENSOR;
        picked.picked_up_at_sim_time = round2(sim_time_s_);
        if (!destination_id.empty()) {
            picked.destination = destination_id;
        }
    } else {
        picked.id                    = "item_" + std::to_string(next_item_id_++);
        picked.name                  = requested_item_name.empty() ? "Unbenannte Ladung" : requested_item_name;
        picked.physics_tags          = supervisor_inferred_tags.empty()
                                           ? std::vector<PhysicsTag>{PhysicsTag::STANDARD}
                                           : supervisor_inferred_tags;
        picked.origin                = std::string(location_id);
        picked.destination           = destination_id;
        picked.source                = CargoSource::SUPERVISOR_DYNAMIC;
        picked.picked_up_at_sim_time = round2(sim_time_s_);
    }

    memory_.tray.push_back(picked);

    const bool non_standard =
        picked.has_tag(PhysicsTag::TIME_CRITICAL) ||
        picked.has_tag(PhysicsTag::SPILL_SENSITIVE) ||
        picked.has_tag(PhysicsTag::FRAGILE_HEAVY);

    // Compute updated speed limit right after loading the tray
    double min_vis_dist = std::numeric_limits<double>::infinity();
    for (const auto& mp : persons_) {
        if (mp.state.visible_to_robot) {
            min_vis_dist = std::min(min_vis_dist, robot_.position().distance_to(mp.state.position()));
        }
    }
    const SpeedLimitInfo new_limit = Guardrail::compute_effective_speed_limit(memory_.tray, min_vis_dist);

    MemoryEntry entry;
    entry.sim_time_s   = round2(sim_time_s_);
    entry.timestamp    = current_wall_time_str();
    entry.action       = MissionActionType::PICKUP;
    entry.location_id  = std::string(location_id);
    entry.item_name    = picked.name;
    entry.physics_tags = picked.physics_tags;
    entry.outcome      = MemoryOutcome::COMPLETED;
    entry.note         = (picked.source == CargoSource::PREPLACED_SENSOR
                              ? "Tablett-Sensor erkannt: "
                              : "Dynamisch aufgenommen: ") +
                         format_tags(picked.physics_tags);
    memory_.history.push_back(std::move(entry));

    add_log(
        LogCategory::SENSOR_EVENT,
        non_standard ? LogSeverity::WARNING : LogSeverity::INFO,
        "Tablett-Sensor (PICKUP): " + picked.name,
        "Aufgenommen an '" + std::string(location_id) + "' [" + format_tags(picked.physics_tags) +
            "] (Quelle: " + std::string(to_string(picked.source)) +
            "). Aktuelles Tempolimit: " + fmt2(new_limit.effective_max_speed_mps) +
            " m/s (" + new_limit.limiting_factor + ").",
        nlohmann::json{
            {"item", picked},
            {"effective_max_speed_mps", new_limit.effective_max_speed_mps},
            {"limiting_factor", new_limit.limiting_factor}
        });

    res.ok                           = true;
    res.item                         = std::move(picked);
    res.discovered_non_standard_tags = non_standard;
    return res;
}

ActionResult RestaurantSimulation::execute_deliver(
    std::string_view location_id,
    const std::string& item_name)
{
    if (!map_.is_valid_location_id(location_id)) {
        return {false, "Ungültige Ziel-ID '" + std::string(location_id) + "' für DELIVER."};
    }
    if (!is_at_location(location_id)) {
        return {false, "Roboter befindet sich nicht an '" + std::string(location_id) + "'."};
    }
    if (memory_.tray.empty()) {
        return {false, "Tablett ist leer – kein Gegenstand zum Abliefern vorhanden."};
    }

    const std::string norm_req = normalize_german(item_name);
    std::optional<std::size_t> match_idx;

    // 1. Exact name match on tray
    for (std::size_t i = 0; i < memory_.tray.size(); ++i) {
        if (!norm_req.empty() && normalize_german(memory_.tray[i].name) == norm_req) {
            match_idx = i;
            break;
        }
    }
    // 2. Substring name match on tray
    if (!match_idx && !norm_req.empty()) {
        for (std::size_t i = 0; i < memory_.tray.size(); ++i) {
            const std::string norm_t = normalize_german(memory_.tray[i].name);
            if (norm_t.find(norm_req) != std::string::npos || norm_req.find(norm_t) != std::string::npos) {
                match_idx = i;
                break;
            }
        }
    }
    // 3. Matching destination on tray
    if (!match_idx) {
        for (std::size_t i = 0; i < memory_.tray.size(); ++i) {
            if (memory_.tray[i].destination == location_id) {
                match_idx = i;
                break;
            }
        }
    }
    // 4. Fallback to first tray item if generic/empty request
    if (!match_idx && is_generic_item_placeholder(norm_req)) {
        match_idx = 0;
    }

    if (!match_idx) {
        return {false, "Gegenstand '" + item_name + "' befindet sich nicht auf dem Tablett."};
    }

    const CargoItem delivered = memory_.tray[*match_idx];
    memory_.tray.erase(memory_.tray.begin() + static_cast<std::ptrdiff_t>(*match_idx));

    MemoryEntry entry;
    entry.sim_time_s   = round2(sim_time_s_);
    entry.timestamp    = current_wall_time_str();
    entry.action       = MissionActionType::DELIVER;
    entry.location_id  = std::string(location_id);
    entry.item_name    = delivered.name;
    entry.physics_tags = delivered.physics_tags;
    entry.outcome      = MemoryOutcome::COMPLETED;
    entry.note         = "'" + delivered.name + "' an '" + std::string(location_id) + "' abgeliefert.";
    memory_.history.push_back(std::move(entry));

    add_log(
        LogCategory::EXECUTION,
        LogSeverity::SUCCESS,
        "DELIVER abgeschlossen: " + delivered.name,
        "'" + delivered.name + "' erfolgreich an '" + std::string(location_id) + "' abgeliefert.",
        nlohmann::json{{"item_name", delivered.name}, {"location_id", location_id}});

    return {true, ""};
}

ActionResult RestaurantSimulation::start_service(
    std::string_view location_id,
    const std::string& service_description,
    double dwell_time_s)
{
    if (!map_.is_valid_location_id(location_id)) {
        return {false, "Ungültige Ziel-ID '" + std::string(location_id) + "' für SERVICE."};
    }
    if (!is_at_location(location_id)) {
        return {false, "Roboter befindet sich nicht an '" + std::string(location_id) + "'."};
    }

    const double clamped_dwell    = std::clamp(dwell_time_s, 0.5, 10.0);
    robot_.status                 = RobotStatus::SERVICING;
    robot_.speed_mps              = 0.0;
    robot_.active_service_label   = service_description.empty() ? "Service" : service_description;
    robot_.service_remaining_s    = clamped_dwell;
    active_service_location_      = std::string(location_id);

    add_log(
        LogCategory::EXECUTION,
        LogSeverity::INFO,
        "SERVICE gestartet: " + robot_.active_service_label,
        "Führe '" + robot_.active_service_label + "' an '" + std::string(location_id) +
            "' aus (" + fmt2(clamped_dwell) + " s Verweilzeit).",
        nlohmann::json{
            {"location_id", location_id},
            {"service_description", robot_.active_service_label},
            {"dwell_time_s", clamped_dwell}
        });

    return {true, ""};
}

// =============================================================================
// World Item Management
// =============================================================================

CargoItem RestaurantSimulation::place_world_item(
    const std::string& name,
    const std::string& location_id,
    std::vector<PhysicsTag> physics_tags)
{
    CargoItem item;
    item.id           = "item_" + std::to_string(next_item_id_++);
    item.name         = name.empty() ? "Gegenstand" : name;
    item.origin       = map_.is_valid_location_id(location_id) ? location_id : map_.kitchen.id;
    item.physics_tags = physics_tags.empty()
                            ? std::vector<PhysicsTag>{PhysicsTag::STANDARD}
                            : std::move(physics_tags);
    item.source       = CargoSource::PREPLACED_SENSOR;

    world_items_.push_back(item);

    add_log(
        LogCategory::SYSTEM,
        LogSeverity::INFO,
        "Test-Item platziert: " + item.name,
        "'" + item.name + "' an '" + item.origin + "' platziert [" + format_tags(item.physics_tags) + "].",
        nlohmann::json{{"item", item}});

    return item;
}

bool RestaurantSimulation::remove_world_item(std::string_view item_id) {
    const auto it = std::find_if(world_items_.begin(), world_items_.end(),
                                 [&](const CargoItem& c) { return c.id == item_id; });
    if (it == world_items_.end()) {
        return false;
    }
    world_items_.erase(it);
    return true;
}

void RestaurantSimulation::clear_world_items() {
    world_items_.clear();
}

void RestaurantSimulation::set_active_mission(std::optional<MissionPlan> mission, int current_step_index) {
    active_mission_     = std::move(mission);
    current_step_index_ = active_mission_ ? current_step_index : -1;
}

// =============================================================================
// Logging & Helpers
// =============================================================================

std::uint64_t RestaurantSimulation::add_log(
    LogCategory category,
    LogSeverity severity,
    const std::string& title,
    const std::string& message,
    nlohmann::json details)
{
    LogEvent ev;
    ev.id         = next_log_id_++;
    ev.sim_time_s = round2(sim_time_s_);
    ev.timestamp  = current_wall_time_str();
    ev.category   = category;
    ev.severity   = severity;
    ev.title      = title;
    ev.message    = message;
    ev.details    = std::move(details);

    logs_.push_back(std::move(ev));
    if (logs_.size() > kMaxLogSize) {
        logs_.erase(logs_.begin(), logs_.begin() + static_cast<std::ptrdiff_t>(logs_.size() - kMaxLogSize));
    }
    return next_log_id_ - 1;
}

std::vector<LogEvent> RestaurantSimulation::get_logs_since(std::uint64_t since_id, std::size_t limit) const {
    std::vector<LogEvent> out;
    for (const auto& ev : logs_) {
        if (ev.id > since_id) {
            out.push_back(ev);
            if (out.size() >= limit) break;
        }
    }
    return out;
}

void RestaurantSimulation::set_robot_pose(double x, double y, double yaw_rad) {
    robot_.x         = x;
    robot_.y         = y;
    robot_.yaw_rad   = yaw_rad;
    robot_.speed_mps = 0.0;
    refresh_person_sensors(false);
}

void RestaurantSimulation::set_persons(const std::vector<Person>& persons) {
    persons_.clear();
    persons_.reserve(persons.size());
    for (const auto& p : persons) {
        MovingPerson mp;
        mp.state = p;
        persons_.push_back(std::move(mp));
    }
    refresh_person_sensors(false);
}

std::vector<Person> RestaurantSimulation::all_persons() const {
    std::vector<Person> out;
    out.reserve(persons_.size());
    for (const auto& mp : persons_) {
        out.push_back(mp.state);
    }
    return out;
}

std::string RestaurantSimulation::current_wall_time_str() const {
    const std::time_t now = std::time(nullptr);
    std::tm tm_buf{};
#ifdef _WIN32
    localtime_s(&tm_buf, &now);
#else
    localtime_r(&now, &tm_buf);
#endif
    std::ostringstream oss;
    oss << std::put_time(&tm_buf, "%H:%M:%S");
    return oss.str();
}

std::string RestaurantSimulation::format_tags(const std::vector<PhysicsTag>& tags) const {
    std::string out;
    for (std::size_t i = 0; i < tags.size(); ++i) {
        if (i > 0) out += ", ";
        out += to_string(tags[i]);
    }
    return out;
}

} // namespace rs
