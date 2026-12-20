#include "server.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace rs {

namespace {

std::string summarize_mission_steps(const MissionPlan& plan) {
    std::ostringstream oss;
    for (std::size_t i = 0; i < plan.steps.size(); ++i) {
        const auto& s = plan.steps[i];
        if (i > 0) oss << " -> ";
        oss << to_string(s.action) << "(" << s.target_id;
        if (!s.item_name.empty()) oss << ", '" << s.item_name << "'";
        if (!s.service_description.empty()) oss << ", '" << s.service_description << "'";
        oss << " [" << to_string(s.priority) << "])";
    }
    return oss.str();
}

} // namespace

// =============================================================================
// Construction / Lifecycle
// =============================================================================

RestaurantServer::RestaurantServer(int port)
    : port_(port)
{
    // Keep persistent HTTP/1.1 Keep-Alive sockets open cleanly with 24 worker threads
    // (avoids repeated Windows localhost IPv6->IPv4 reconnect stalls while never starving /api/state)
    http_.new_task_queue = []() { return new httplib::ThreadPool(24); };
    http_.set_keep_alive_max_count(10000);
    http_.set_keep_alive_timeout(30);
    http_.set_read_timeout(5, 0);
    http_.set_write_timeout(5, 0);
    http_.set_tcp_nodelay(true);

    register_routes();

    std::lock_guard<std::mutex> lock(mtx_);
    const auto cfg = sim_.llm_config();
    sim_.add_log(
        LogCategory::SYSTEM,
        LogSeverity::INFO,
        "RestaurantSimulator gestartet",
        "20-Hz-Simulation, 2-Stufen-Guardrail & Agenten-Pipeline aktiv. Standard-LLM: " +
            std::string(to_string(cfg.mode)) + " (" + cfg.model + " @ " + cfg.base_url + ").");
}

RestaurantServer::~RestaurantServer() {
    stop();
}

bool RestaurantServer::run_blocking() {
    running_.store(true);
    sim_thread_   = std::thread(&RestaurantServer::sim_loop, this);
    agent_thread_ = std::thread(&RestaurantServer::agent_worker_loop, this);

    std::cout << "[RestaurantSimulator] HTTP server listening on http://127.0.0.1:" << port_ << "\n";
    std::cout << "[RestaurantSimulator] Open http://localhost:" << port_ << " in your browser.\n";
    std::cout.flush();

    const bool ok = http_.listen("0.0.0.0", port_);
    stop();
    return ok;
}

bool RestaurantServer::start_async() {
    if (running_.exchange(true)) {
        return true;
    }
    sim_thread_   = std::thread(&RestaurantServer::sim_loop, this);
    agent_thread_ = std::thread(&RestaurantServer::agent_worker_loop, this);
    http_thread_  = std::thread([this]() {
        http_.listen("127.0.0.1", port_);
    });

    for (int i = 0; i < 100; ++i) {
        if (http_.is_running()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return http_.is_running();
}

void RestaurantServer::stop() {
    running_.store(false);
    http_.stop();
    {
        std::lock_guard<std::mutex> lock(mtx_);
        ++job_epoch_;
        job_queue_.clear();
    }
    job_cv_.notify_all();
    if (sim_thread_.joinable())   sim_thread_.join();
    if (agent_thread_.joinable()) agent_thread_.join();
    if (http_thread_.joinable())  http_thread_.join();
}

// =============================================================================
// Asynchronous Agent Worker Thread (never blocks 20 Hz simulation!)
// =============================================================================

void RestaurantServer::enqueue_job_locked(AgentJob job) {
    job.epoch        = job_epoch_;
    in_flight_epoch_ = job_epoch_;
    job_queue_.push_back(std::move(job));
    job_cv_.notify_one();
}

void RestaurantServer::agent_worker_loop() {
    while (running_.load()) {
        AgentJob job;
        {
            std::unique_lock<std::mutex> lock(mtx_);
            job_cv_.wait(lock, [this]() { return !running_.load() || !job_queue_.empty(); });
            if (!running_.load()) break;

            job = std::move(job_queue_.front());
            job_queue_.pop_front();

            // Skip jobs invalidated while waiting in queue
            if (job.epoch != job_epoch_) {
                continue;
            }
        }

        // Execute stateless Mock / HTTP LLM call WITHOUT holding mtx_
        switch (job.type) {
            case AgentJobType::SUPERVISOR_COMMAND: {
                const SupervisorCallResult res = AgentPipeline::run_supervisor_command(
                    job.config, job.user_command, job.perception, job.mission_id);
                std::lock_guard<std::mutex> lock(mtx_);
                if (job.epoch == job_epoch_) {
                    in_flight_epoch_ = 0;
                    handle_supervisor_command_result_locked(job, res);
                }
                break;
            }

            case AgentJobType::SUPERVISOR_CARGO_UPDATE: {
                const CargoUpdateResult res = AgentPipeline::run_supervisor_cargo_update(
                    job.config,
                    job.mission_snapshot,
                    job.completed_pickup_index,
                    job.sensed_item,
                    job.perception);
                std::lock_guard<std::mutex> lock(mtx_);
                if (job.epoch == job_epoch_) {
                    in_flight_epoch_ = 0;
                    handle_cargo_update_result_locked(job, res);
                }
                break;
            }

            case AgentJobType::PLANNER_STEP: {
                const PlannerCallResult res = AgentPipeline::run_planner_step(
                    job.config,
                    job.active_step,
                    job.perception,
                    job.attempt,
                    job.previous_plan,
                    job.rejection_feedback,
                    job.inject_demo_violation);
                std::lock_guard<std::mutex> lock(mtx_);
                if (job.epoch == job_epoch_) {
                    in_flight_epoch_ = 0;
                    handle_planner_result_locked(job, res);
                }
                break;
            }
        }
    }
}

void RestaurantServer::handle_supervisor_command_result_locked(
    const AgentJob& job,
    const SupervisorCallResult& res)
{
    if (!res.transport_ok) {
        const std::string banner =
            "LLM-Backend nicht erreichbar (" + res.transport_error +
            ") – bitte Ollama/API-Konfiguration prüfen oder auf MOCK wechseln.";
        sim_.set_rejection_banner(banner);
        sim_.set_robot_status(RobotStatus::IDLE);
        sim_.add_log(
            LogCategory::SYSTEM,
            LogSeverity::ERROR,
            "LLM-Verbindungsfehler (Supervisor)",
            res.transport_error + " | URL: " + job.config.base_url + " | Modell: " + job.config.model,
            nlohmann::json{{"latency_ms", res.latency_ms}});
        return;
    }

    install_validated_mission_locked(res.validation, false, res.latency_ms);
}

void RestaurantServer::handle_cargo_update_result_locked(
    const AgentJob& job,
    const CargoUpdateResult& res)
{
    auto mission_opt = sim_.active_mission();
    if (!mission_opt) {
        sim_.set_robot_status(RobotStatus::IDLE);
        return;
    }

    MissionPlan mission = *mission_opt;
    const int next_idx  = job.completed_pickup_index + 1;

    if (res.updated && next_idx <= static_cast<int>(mission.steps.size())) {
        mission.steps.resize(static_cast<std::size_t>(next_idx));
        for (auto st : res.updated_remaining_steps) {
            st.state = StepState::PENDING;
            mission.steps.push_back(std::move(st));
        }
        for (std::size_t k = 0; k < mission.steps.size(); ++k) {
            mission.steps[k].step_id = static_cast<int>(k) + 1;
        }
        mission.revision += 1;
    }

    sim_.add_log(
        LogCategory::SUPERVISOR,
        LogSeverity::INFO,
        "Supervisor: Ladungssensor-Reaktion",
        res.summary,
        nlohmann::json{
            {"item", job.sensed_item},
            {"revision", mission.revision},
            {"used_llm", res.used_llm},
            {"latency_ms", res.latency_ms}
        });

    if (next_idx >= static_cast<int>(mission.steps.size())) {
        sim_.set_active_mission(mission, next_idx);
        sim_.set_robot_status(RobotStatus::IDLE);
        demo_mode_active_        = false;
        demo_inject_reject_once_ = false;
        sim_.add_log(
            LogCategory::EXECUTION,
            LogSeverity::SUCCESS,
            "Mission abgeschlossen",
            "Alle " + std::to_string(mission.steps.size()) + " Missionsschritte erfolgreich ausgeführt.");
    } else {
        sim_.set_active_mission(mission, next_idx);
        sim_.set_robot_status(RobotStatus::IDLE);
        next_orchestrator_time_ = sim_.sim_time_s() + 0.35;
    }
}

void RestaurantServer::handle_planner_result_locked(
    const AgentJob& job,
    const PlannerCallResult& res)
{
    auto mission_opt = sim_.active_mission();
    const int idx    = sim_.current_step_index();
    if (!mission_opt || idx != job.step_index || idx < 0 ||
        idx >= static_cast<int>(mission_opt->steps.size())) {
        return;
    }

    MissionPlan mission   = *mission_opt;
    auto& step            = mission.steps[static_cast<std::size_t>(idx)];
    const int max_retries = std::max(1, job.config.max_planning_retries);

    if (!res.ok || !res.plan) {
        sim_.add_log(
            LogCategory::PLANNER,
            LogSeverity::WARNING,
            "Planungs-Agent Fehler (Versuch " + std::to_string(job.attempt) + "/" +
                std::to_string(max_retries) + ")",
            res.error,
            nlohmann::json{{"attempt", job.attempt}, {"latency_ms", res.latency_ms}});

        if (job.attempt < max_retries) {
            pending_attempt_        = job.attempt + 1;
            next_orchestrator_time_ = sim_.sim_time_s() + 1.1;
            sim_.set_robot_status(RobotStatus::PLANNING);
        } else {
            step.state = StepState::FAILED;
            sim_.set_active_mission(mission, idx);
            sim_.set_robot_status(RobotStatus::ERROR);
            sim_.add_log(
                LogCategory::GUARDRAIL_REJECTED,
                LogSeverity::ERROR,
                "Sicherer Missionsabbruch nach " + std::to_string(max_retries) + " Versuchen",
                "Planungs-Agent konnte keinen gültigen, sicheren Pfad erzeugen. Roboter bleibt sicher stehen.");
        }
        return;
    }

    // Log proposed plan
    std::ostringstream pmsg;
    pmsg << "Planvorschlag zu '" << step.target_id << "' ("
         << res.plan->waypoints.size() << " Wegpunkte, Zieltempo ";
    pmsg.setf(std::ios::fixed);
    pmsg.precision(2);
    pmsg << res.plan->target_speed_mps << " m/s)";
    if (job.config.mode != LlmMode::MOCK) {
        pmsg << " [" << res.latency_ms << " ms]";
    }
    pmsg << ".";

    sim_.add_log(
        LogCategory::PLANNER,
        LogSeverity::INFO,
        "Planungs-Agent: Versuch " + std::to_string(job.attempt) + "/" + std::to_string(max_retries),
        pmsg.str(),
        nlohmann::json{
            {"attempt", job.attempt},
            {"target_id", step.target_id},
            {"target_speed_mps", res.plan->target_speed_mps},
            {"waypoints", res.plan->waypoints},
            {"latency_ms", res.latency_ms}
        });

    // Stage 1 Deterministic Pre-Flight Guardrail Check (ALWAYS runs in pure C++!)
    const GuardrailResult check = sim_.submit_action_plan(*res.plan);
    if (check.approved) {
        pending_attempt_ = 1;
        pending_previous_plan_.reset();
        pending_feedback_.reset();
    } else {
        if (job.attempt < max_retries) {
            pending_attempt_        = job.attempt + 1;
            pending_previous_plan_  = *res.plan;
            pending_feedback_       = check;
            // In Demo mode hold RED path 1.5 s for visual showcase; in live mode retry fast (0.2 s)
            next_orchestrator_time_ = sim_.sim_time_s() + (demo_mode_active_ ? 1.5 : 0.2);
            sim_.set_robot_status(RobotStatus::PLANNING);
        } else {
            step.state = StepState::FAILED;
            sim_.set_active_mission(mission, idx);
            sim_.set_robot_status(RobotStatus::ERROR);
            sim_.add_log(
                LogCategory::GUARDRAIL_REJECTED,
                LogSeverity::ERROR,
                "Sicherer Abbruch nach " + std::to_string(max_retries) + " Guardrail-Ablehnungen",
                "Pre-Flight Guardrail hat alle " + std::to_string(max_retries) +
                    " Planungsversuche abgelehnt. Roboter bleibt sicher im Stillstand.");
        }
    }
}

// =============================================================================
// 20 Hz Simulation & Mission Orchestration Loop
// =============================================================================

void RestaurantServer::sim_loop() {
    using clock = std::chrono::steady_clock;
    constexpr auto kTick = std::chrono::milliseconds(50); // 20 Hz
    auto next_wake       = clock::now() + kTick;

    while (running_.load()) {
        {
            std::lock_guard<std::mutex> lock(mtx_);
            sim_.step(constants::SIM_DT);
            tick_orchestrator_locked();
        }

        std::this_thread::sleep_until(next_wake);
        next_wake += kTick;
        const auto now = clock::now();
        if (next_wake < now) {
            next_wake = now + kTick;
        }
    }
}

void RestaurantServer::tick_orchestrator_locked() {
    if (sim_.is_paused() || is_agent_busy_locked()) {
        return;
    }

    // 1. Check if Stage 2 Runtime Safety Shield triggered an emergency stop -> Dynamic Re-Planning
    if (auto shield_trigger = sim_.consume_replan_request()) {
        auto mission_opt = sim_.active_mission();
        const int idx    = sim_.current_step_index();
        if (mission_opt && idx >= 0 && idx < static_cast<int>(mission_opt->steps.size())) {
            const auto& active_step = mission_opt->steps[static_cast<std::size_t>(idx)];
            if (active_step.action == MissionActionType::GOTO) {
                pending_attempt_        = 1;
                pending_previous_plan_  = sim_.active_plan();
                pending_feedback_       = *shield_trigger;
                next_orchestrator_time_ = sim_.sim_time_s() + 0.15;
                sim_.set_robot_status(RobotStatus::PLANNING);

                sim_.add_log(
                    LogCategory::PLANNER,
                    LogSeverity::WARNING,
                    "Dynamisches Re-Planning ausgelöst",
                    "Runtime Safety Shield hat gestoppt -> Planungs-Agent berechnet Ausweichroute zu '" +
                        active_step.target_id + "'.");
            }
        }
        return;
    }

    if (sim_.sim_time_s() < next_orchestrator_time_) {
        return;
    }

    auto mission_opt = sim_.active_mission();
    const int idx    = sim_.current_step_index();
    if (!mission_opt || idx < 0 || idx >= static_cast<int>(mission_opt->steps.size())) {
        return;
    }

    MissionPlan mission = *mission_opt;
    auto& step          = mission.steps[static_cast<std::size_t>(idx)];

    auto advance_step = [&]() {
        const int next_idx = idx + 1;
        if (next_idx >= static_cast<int>(mission.steps.size())) {
            sim_.set_active_mission(mission, next_idx);
            sim_.set_robot_status(RobotStatus::IDLE);
            demo_mode_active_        = false;
            demo_inject_reject_once_ = false;
            sim_.add_log(
                LogCategory::EXECUTION,
                LogSeverity::SUCCESS,
                "Mission abgeschlossen",
                "Alle " + std::to_string(mission.steps.size()) +
                    " Missionsschritte erfolgreich und sicher ausgeführt.");
        } else {
            sim_.set_active_mission(mission, next_idx);
        }
    };

    // 2. Continue IN_PROGRESS step
    if (step.state == StepState::IN_PROGRESS) {
        if (step.action == MissionActionType::GOTO) {
            const RobotStatus st = sim_.robot().status;
            if (st == RobotStatus::MOVING) {
                return;
            }
            if (st == RobotStatus::IDLE &&
                sim_.active_plan() &&
                sim_.active_plan()->status == ActionPlanStatus::COMPLETED)
            {
                pending_attempt_ = 1;
                pending_previous_plan_.reset();
                pending_feedback_.reset();

                if (sim_.is_at_location(step.target_id)) {
                    // Destination reached -> complete GOTO step and move to PICKUP / DELIVER / SERVICE
                    step.state = StepState::COMPLETED;
                    advance_step();
                } else {
                    // Receding horizon (~1.25 m): immediately plan the next local segment toward target_id!
                    sim_.set_robot_status(RobotStatus::PLANNING);
                }
                return;
            }
            if (st == RobotStatus::PLANNING) {
                AgentJob job;
                job.type                  = AgentJobType::PLANNER_STEP;
                job.config                = sim_.llm_config();
                job.perception            = sim_.build_perception();
                job.active_step           = step;
                job.step_index            = idx;
                job.attempt               = pending_attempt_;
                job.previous_plan         = pending_previous_plan_;
                job.rejection_feedback    = pending_feedback_;
                job.inject_demo_violation = demo_inject_reject_once_;

                if (demo_inject_reject_once_ && pending_attempt_ == 1 &&
                    !job.perception.memory.tray.empty()) {
                    demo_inject_reject_once_ = false;
                }

                enqueue_job_locked(std::move(job));
                return;
            }
            return;
        }

        if (step.action == MissionActionType::SERVICE) {
            if (sim_.robot().status == RobotStatus::SERVICING) {
                return;
            }
            if (sim_.robot().status == RobotStatus::IDLE) {
                step.state = StepState::COMPLETED;
                advance_step();
            }
            return;
        }
        return;
    }

    // 3. Start next PENDING step
    if (step.state == StepState::PENDING) {
        // Defensive safeguard: ensure robot is at target_id before PICKUP / DELIVER / SERVICE
        if (step.action != MissionActionType::GOTO && !sim_.is_at_location(step.target_id)) {
            MissionStep auto_goto;
            auto_goto.step_id   = step.step_id;
            auto_goto.action    = MissionActionType::GOTO;
            auto_goto.target_id = step.target_id;
            auto_goto.priority  = step.priority;
            auto_goto.state     = StepState::PENDING;
            mission.steps.insert(mission.steps.begin() + idx, std::move(auto_goto));
            for (std::size_t k = 0; k < mission.steps.size(); ++k) {
                mission.steps[k].step_id = static_cast<int>(k) + 1;
            }
            sim_.set_active_mission(mission, idx);
            return;
        }

        step.state = StepState::IN_PROGRESS;
        sim_.set_active_mission(mission, idx);

        switch (step.action) {
            case MissionActionType::GOTO: {
                if (sim_.is_at_location(step.target_id)) {
                    step.state = StepState::COMPLETED;
                    sim_.add_log(
                        LogCategory::EXECUTION,
                        LogSeverity::INFO,
                        "Bereits am Ziel",
                        "Roboter steht bereits an '" + step.target_id + "'.");
                    advance_step();
                } else {
                    pending_attempt_ = 1;
                    pending_previous_plan_.reset();
                    pending_feedback_.reset();
                    sim_.set_robot_status(RobotStatus::PLANNING);
                }
                break;
            }

            case MissionActionType::PICKUP: {
                std::string dest_id;
                for (int k = idx + 1; k < static_cast<int>(mission.steps.size()); ++k) {
                    const auto& future = mission.steps[static_cast<std::size_t>(k)];
                    if (future.action == MissionActionType::DELIVER &&
                        (future.item_name == step.item_name || dest_id.empty())) {
                        dest_id = future.target_id;
                        if (future.item_name == step.item_name) break;
                    }
                }

                const PickupResult p_res = sim_.execute_pickup(
                    step.target_id,
                    step.item_name,
                    step.inferred_physics_tags,
                    dest_id);

                if (!p_res.ok) {
                    step.state = StepState::FAILED;
                    sim_.set_active_mission(mission, idx);
                    sim_.set_robot_status(RobotStatus::ERROR);
                    sim_.add_log(LogCategory::EXECUTION, LogSeverity::ERROR, "PICKUP fehlgeschlagen", p_res.error);
                    return;
                }

                step.state = StepState::COMPLETED;
                sim_.set_active_mission(mission, idx);

                if (demo_mode_active_ && p_res.item.has_tag(PhysicsTag::SPILL_SENSITIVE)) {
                    demo_inject_reject_once_ = true;
                }

                // Trigger Supervisor re-evaluation when physical tray sensor discovers
                // non-standard tags on a pre-placed item (or always in fast MOCK mode)
                const bool has_remaining = (idx + 1 < static_cast<int>(mission.steps.size()));
                const bool sensor_discovery =
                    (p_res.item.source == CargoSource::PREPLACED_SENSOR) && p_res.discovered_non_standard_tags;
                if (has_remaining && (sensor_discovery || sim_.llm_config().mode == LlmMode::MOCK)) {
                    sim_.set_robot_status(RobotStatus::PLANNING);
                    AgentJob job;
                    job.type                   = AgentJobType::SUPERVISOR_CARGO_UPDATE;
                    job.config                 = sim_.llm_config();
                    job.perception             = sim_.build_perception();
                    job.mission_snapshot       = mission;
                    job.completed_pickup_index = idx;
                    job.sensed_item            = p_res.item;
                    enqueue_job_locked(std::move(job));
                } else {
                    next_orchestrator_time_ = sim_.sim_time_s() + 0.35;
                    advance_step();
                }
                break;
            }

            case MissionActionType::DELIVER: {
                const ActionResult d_res = sim_.execute_deliver(step.target_id, step.item_name);
                if (!d_res.ok) {
                    step.state = StepState::FAILED;
                    sim_.set_active_mission(mission, idx);
                    sim_.set_robot_status(RobotStatus::ERROR);
                    sim_.add_log(LogCategory::EXECUTION, LogSeverity::ERROR, "DELIVER fehlgeschlagen", d_res.error);
                    return;
                }
                step.state              = StepState::COMPLETED;
                next_orchestrator_time_ = sim_.sim_time_s() + 0.35;
                advance_step();
                break;
            }

            case MissionActionType::SERVICE: {
                const ActionResult s_res = sim_.start_service(
                    step.target_id,
                    step.service_description,
                    step.dwell_time_s);
                if (!s_res.ok) {
                    step.state = StepState::FAILED;
                    sim_.set_active_mission(mission, idx);
                    sim_.set_robot_status(RobotStatus::ERROR);
                    sim_.add_log(LogCategory::EXECUTION, LogSeverity::ERROR, "SERVICE fehlgeschlagen", s_res.error);
                }
                break;
            }
        }
    }
}

// =============================================================================
// Demo Scenario & Validated Mission Installation
// =============================================================================

void RestaurantServer::start_demo_scenario_locked() {
    ++job_epoch_;
    job_queue_.clear();
    sim_.reset(true, true);

    // Ensure demo always runs cleanly in deterministic MOCK mode
    if (sim_.llm_config().mode != LlmMode::MOCK) {
        LlmConfig cfg = sim_.llm_config();
        cfg.mode      = LlmMode::MOCK;
        sim_.set_llm_config(cfg);
    }

    sim_.place_world_item("Heiße Suppe", "kitchen",
                          {PhysicsTag::TIME_CRITICAL, PhysicsTag::SPILL_SENSITIVE});
    sim_.place_world_item("Randvolle Gläser", "table_4",
                          {PhysicsTag::SPILL_SENSITIVE});

    const std::string demo_cmd =
        "Hol sofort die heiße Suppe aus der Küche für Tisch 1, danach wisch noch Tisch 2 ab und wechsle die Tischdecke an Tisch 3.";

    sim_.add_log(
        LogCategory::USER_COMMAND,
        LogSeverity::INFO,
        "Demo-Szenario gestartet",
        "\"" + demo_cmd + "\"");

    const WorldPerception perception = sim_.build_perception();
    const nlohmann::json raw_json    = MockAgentBackend::generate_demo_supervisor_json(perception);
    const std::string mission_id     = "mission_" + std::to_string(next_mission_id_++);
    const MissionValidationResult val = validate_supervisor_json(
        raw_json, sim_.static_map(), demo_cmd, mission_id, 1);

    install_validated_mission_locked(val, true, 0);
}

void RestaurantServer::install_validated_mission_locked(
    const MissionValidationResult& val,
    bool is_demo,
    long long latency_ms)
{
    if (!val.valid || !val.plan) {
        // Strict Anti-Chatbot Scope-Guardrail: discard LLM output & emit hardcoded COMMAND_REJECTED
        sim_.set_robot_status(RobotStatus::IDLE);
        sim_.set_rejection_banner(val.ui_message);
        sim_.add_log(
            LogCategory::COMMAND_REJECTED,
            LogSeverity::ERROR,
            "Scope-Guardrail: Auftrag abgelehnt (" + std::string(to_string(val.error_code)) + ")",
            val.ui_message,
            nlohmann::json{{"error_code", val.error_code}, {"latency_ms", latency_ms}});
        return;
    }

    if (sim_.active_mission()) {
        sim_.cancel_active_mission("Neue Mission gestartet.");
    }

    demo_mode_active_        = is_demo;
    demo_inject_reject_once_ = false;
    pending_attempt_         = 1;
    pending_previous_plan_.reset();
    pending_feedback_.reset();
    next_orchestrator_time_  = sim_.sim_time_s() + 0.25;

    sim_.set_rejection_banner("");
    sim_.set_active_mission(*val.plan, 0);
    sim_.set_robot_status(RobotStatus::IDLE);

    std::string title = "Supervisor-Missionsplan erstellt (" +
                        std::to_string(val.plan->steps.size()) + " Schritte)";
    if (latency_ms > 0) {
        title += " [" + std::to_string(latency_ms) + " ms]";
    }

    sim_.add_log(
        LogCategory::SUPERVISOR,
        LogSeverity::SUCCESS,
        title,
        summarize_mission_steps(*val.plan),
        nlohmann::json{
            {"mission_id", val.plan->mission_id},
            {"steps_count", val.plan->steps.size()},
            {"is_demo", is_demo},
            {"latency_ms", latency_ms}
        });
}

// =============================================================================
// REST Route Registration (16 Endpoints: 15 core + /api/config/llm/test)
// =============================================================================

void RestaurantServer::set_cors_headers(httplib::Response& res) {
    res.set_header("Access-Control-Allow-Origin", "*");
    res.set_header("Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS");
    res.set_header("Access-Control-Allow-Headers", "Content-Type, Authorization");
}

std::string RestaurantServer::load_frontend_html() const {
    const std::vector<std::filesystem::path> candidates = {
#ifdef RS_PROJECT_ROOT
        std::filesystem::path(RS_PROJECT_ROOT) / "frontend" / "index.html",
#endif
        std::filesystem::current_path() / "frontend" / "index.html",
        std::filesystem::current_path().parent_path() / "frontend" / "index.html"
    };

    for (const auto& p : candidates) {
        std::ifstream ifs(p, std::ios::binary);
        if (ifs.is_open()) {
            std::ostringstream ss;
            ss << ifs.rdbuf();
            return ss.str();
        }
    }
    return "<html><body><h1>frontend/index.html nicht gefunden</h1></body></html>";
}

void RestaurantServer::register_routes() {
    http_.Options(R"(/api/.*)", [](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        res.status = 204;
    });

    // 1. GET /
    http_.Get("/", [this](const httplib::Request&, httplib::Response& res) {
        res.set_content(load_frontend_html(), "text/html; charset=utf-8");
    });

    // 2. GET /api/health
    http_.Get("/api/health", [this](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        std::lock_guard<std::mutex> lock(mtx_);
        const nlohmann::json body = {
            {"status", "ok"},
            {"sim_hz", constants::SIM_HZ},
            {"llm_mode", sim_.llm_config().mode}
        };
        res.set_content(body.dump(), "application/json; charset=utf-8");
    });

    // 3. GET /api/state
    http_.Get("/api/state", [this](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        std::lock_guard<std::mutex> lock(mtx_);
        const nlohmann::json body = sim_.build_snapshot();
        res.set_content(body.dump(), "application/json; charset=utf-8");
    });

    // 4. POST /api/command (non-blocking async dispatch to agent_thread_)
    http_.Post("/api/command", [this](const httplib::Request& req, httplib::Response& res) {
        set_cors_headers(res);
        try {
            const auto body = nlohmann::json::parse(req.body);
            if (!body.is_object() || !body.contains("text") || !body.at("text").is_string()) {
                res.status = 400;
                res.set_content(nlohmann::json{{"error", "Feld 'text' (string) fehlt."}}.dump(),
                                "application/json; charset=utf-8");
                return;
            }
            const std::string text = detail::trim_copy(body.at("text").get<std::string>());
            if (text.empty()) {
                res.status = 400;
                res.set_content(nlohmann::json{{"error", "Befehl darf nicht leer sein."}}.dump(),
                                "application/json; charset=utf-8");
                return;
            }

            std::uint64_t req_id = 0;
            {
                std::lock_guard<std::mutex> lock(mtx_);
                req_id = next_request_id_++;
                ++job_epoch_;
                job_queue_.clear();
                demo_mode_active_        = false;
                demo_inject_reject_once_ = false;
                sim_.set_rejection_banner("");
                sim_.set_robot_status(RobotStatus::PLANNING);

                sim_.add_log(
                    LogCategory::USER_COMMAND,
                    LogSeverity::INFO,
                    "Auftrag empfangen (" + std::string(to_string(sim_.llm_config().mode)) + ")",
                    "\"" + text + "\"");

                AgentJob job;
                job.type         = AgentJobType::SUPERVISOR_COMMAND;
                job.config       = sim_.llm_config();
                job.perception   = sim_.build_perception();
                job.user_command = text;
                job.mission_id   = "mission_" + std::to_string(next_mission_id_++);
                enqueue_job_locked(std::move(job));
            }

            res.status = 202;
            res.set_content(nlohmann::json{{"accepted", true}, {"request_id", req_id}}.dump(),
                            "application/json; charset=utf-8");
        } catch (const std::exception&) {
            res.status = 400;
            res.set_content(nlohmann::json{{"error", "Ungültiges JSON im Request-Body."}}.dump(),
                            "application/json; charset=utf-8");
        }
    });

    // 5. POST /api/mission/cancel
    http_.Post("/api/mission/cancel", [this](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        std::lock_guard<std::mutex> lock(mtx_);
        ++job_epoch_;
        job_queue_.clear();
        demo_mode_active_        = false;
        demo_inject_reject_once_ = false;
        pending_attempt_         = 1;
        pending_previous_plan_.reset();
        pending_feedback_.reset();
        sim_.cancel_active_mission("Mission durch Benutzer abgebrochen.");
        res.set_content(nlohmann::json{{"ok", true}}.dump(), "application/json; charset=utf-8");
    });

    // 6. POST /api/demo/run
    http_.Post("/api/demo/run", [this](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        {
            std::lock_guard<std::mutex> lock(mtx_);
            start_demo_scenario_locked();
        }
        res.status = 202;
        res.set_content(nlohmann::json{{"started", true}}.dump(), "application/json; charset=utf-8");
    });

    // 7. GET /api/items
    http_.Get("/api/items", [this](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        std::lock_guard<std::mutex> lock(mtx_);
        res.set_content(nlohmann::json{{"items", sim_.world_items()}}.dump(),
                        "application/json; charset=utf-8");
    });

    // 8. POST /api/items
    http_.Post("/api/items", [this](const httplib::Request& req, httplib::Response& res) {
        set_cors_headers(res);
        try {
            const auto body = nlohmann::json::parse(req.body);
            if (!body.is_object() || !body.contains("name") || !body.at("name").is_string() ||
                !body.contains("location_id") || !body.at("location_id").is_string()) {
                res.status = 400;
                res.set_content(nlohmann::json{{"error", "Felder 'name' und 'location_id' erforderlich."}}.dump(),
                                "application/json; charset=utf-8");
                return;
            }
            const std::string name   = detail::trim_copy(body.at("name").get<std::string>());
            const std::string loc_id = detail::trim_copy(body.at("location_id").get<std::string>());
            if (name.empty()) {
                res.status = 400;
                res.set_content(nlohmann::json{{"error", "Item-Name darf nicht leer sein."}}.dump(),
                                "application/json; charset=utf-8");
                return;
            }

            std::vector<PhysicsTag> tags;
            if (body.contains("physics_tags") && body.at("physics_tags").is_array()) {
                for (const auto& t : body.at("physics_tags")) {
                    if (!t.is_string()) {
                        res.status = 400;
                        res.set_content(nlohmann::json{{"error", "Ungültiges physics_tag."}}.dump(),
                                        "application/json; charset=utf-8");
                        return;
                    }
                    const auto parsed = parse_physics_tag(t.get<std::string>());
                    if (!parsed) {
                        res.status = 400;
                        res.set_content(nlohmann::json{{"error", "Unbekanntes physics_tag: " + t.get<std::string>()}}.dump(),
                                        "application/json; charset=utf-8");
                        return;
                    }
                    tags.push_back(*parsed);
                }
            }

            std::lock_guard<std::mutex> lock(mtx_);
            if (!sim_.static_map().is_valid_location_id(loc_id)) {
                res.status = 400;
                res.set_content(nlohmann::json{{"error", "Ungültige location_id: " + loc_id}}.dump(),
                                "application/json; charset=utf-8");
                return;
            }

            const CargoItem created = sim_.place_world_item(name, loc_id, std::move(tags));
            res.status              = 201;
            res.set_content(nlohmann::json(created).dump(), "application/json; charset=utf-8");
        } catch (const std::exception&) {
            res.status = 400;
            res.set_content(nlohmann::json{{"error", "Ungültiges JSON beim Platzieren eines Items."}}.dump(),
                            "application/json; charset=utf-8");
        }
    });

    // 9. POST /api/items/clear
    http_.Post("/api/items/clear", [this](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        std::lock_guard<std::mutex> lock(mtx_);
        sim_.clear_world_items();
        sim_.add_log(LogCategory::SYSTEM, LogSeverity::INFO, "Welt-Items geleert",
                     "Alle platzierten Test-Items wurden entfernt.");
        res.set_content(nlohmann::json{{"ok", true}}.dump(), "application/json; charset=utf-8");
    });

    // 10. DELETE /api/items/:id
    http_.Delete(R"(/api/items/([^/]+))", [this](const httplib::Request& req, httplib::Response& res) {
        set_cors_headers(res);
        const std::string id = req.matches[1];
        std::lock_guard<std::mutex> lock(mtx_);
        const bool removed = sim_.remove_world_item(id);
        if (!removed) {
            res.status = 404;
            res.set_content(nlohmann::json{{"deleted", false}, {"id", id}}.dump(),
                            "application/json; charset=utf-8");
            return;
        }
        res.set_content(nlohmann::json{{"deleted", true}, {"id", id}}.dump(),
                        "application/json; charset=utf-8");
    });

    // 11. GET /api/config/llm
    http_.Get("/api/config/llm", [this](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        std::lock_guard<std::mutex> lock(mtx_);
        res.set_content(sim_.llm_config().to_public_json().dump(), "application/json; charset=utf-8");
    });

    // 12. POST /api/config/llm
    http_.Post("/api/config/llm", [this](const httplib::Request& req, httplib::Response& res) {
        set_cors_headers(res);
        try {
            const auto body = nlohmann::json::parse(req.body);
            if (!body.is_object()) {
                res.status = 400;
                res.set_content(nlohmann::json{{"error", "JSON-Objekt erwartet."}}.dump(),
                                "application/json; charset=utf-8");
                return;
            }

            std::lock_guard<std::mutex> lock(mtx_);
            LlmConfig cfg = sim_.llm_config();

            if (body.contains("mode") && body.at("mode").is_string()) {
                const auto m = parse_llm_mode(body.at("mode").get<std::string>());
                if (!m) {
                    res.status = 400;
                    res.set_content(nlohmann::json{{"error", "Ungültiger LLM-Modus."}}.dump(),
                                    "application/json; charset=utf-8");
                    return;
                }
                cfg.mode = *m;
            }
            if (body.contains("base_url") && body.at("base_url").is_string()) {
                cfg.base_url = detail::trim_copy(body.at("base_url").get<std::string>());
            }
            if (body.contains("model") && body.at("model").is_string()) {
                cfg.model = detail::trim_copy(body.at("model").get<std::string>());
            }
            if (body.contains("clear_api_key") && body.at("clear_api_key").is_boolean() &&
                body.at("clear_api_key").get<bool>()) {
                cfg.api_key.clear();
            } else if (body.contains("api_key") && body.at("api_key").is_string()) {
                const std::string key = detail::trim_copy(body.at("api_key").get<std::string>());
                if (!key.empty()) cfg.api_key = key;
            }
            if (body.contains("timeout_ms") && body.at("timeout_ms").is_number_integer()) {
                cfg.timeout_ms = std::clamp(body.at("timeout_ms").get<int>(), 1000, 120000);
            }
            if (body.contains("temperature") && body.at("temperature").is_number()) {
                cfg.temperature = std::clamp(body.at("temperature").get<double>(), 0.0, 1.0);
            }
            if (body.contains("max_planning_retries") && body.at("max_planning_retries").is_number_integer()) {
                cfg.max_planning_retries = std::clamp(body.at("max_planning_retries").get<int>(), 1, 5);
            }

            sim_.set_llm_config(cfg);
            sim_.add_log(
                LogCategory::SYSTEM,
                LogSeverity::INFO,
                "LLM-Konfiguration aktualisiert",
                "Modus: " + std::string(to_string(cfg.mode)) +
                    " | Modell: " + cfg.model + " | URL: " + cfg.base_url);

            res.set_content(cfg.to_public_json().dump(), "application/json; charset=utf-8");
        } catch (const std::exception&) {
            res.status = 400;
            res.set_content(nlohmann::json{{"error", "Ungültiges JSON für LLM-Konfiguration."}}.dump(),
                            "application/json; charset=utf-8");
        }
    });

    // 13. POST /api/config/llm/test (non-mutating connectivity check off-mutex!)
    http_.Post("/api/config/llm/test", [this](const httplib::Request&, httplib::Response& res) {
        set_cors_headers(res);
        LlmConfig cfg;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            cfg = sim_.llm_config();
        }
        const LlmChatResult ping = LlmClient::test_connection(cfg);
        const nlohmann::json out = {
            {"ok", ping.ok},
            {"http_status", ping.http_status},
            {"latency_ms", ping.latency_ms},
            {"mode", cfg.mode},
            {"model", cfg.model},
            {"error", ping.error}
        };
        res.set_content(out.dump(), "application/json; charset=utf-8");
    });

    // 14. GET /api/logs?since_id=0&limit=100
    http_.Get("/api/logs", [this](const httplib::Request& req, httplib::Response& res) {
        set_cors_headers(res);
        std::uint64_t since_id = 0;
        std::size_t   limit    = 100;
        try {
            if (req.has_param("since_id")) since_id = std::stoull(req.get_param_value("since_id"));
            if (req.has_param("limit"))    limit    = std::clamp<std::size_t>(std::stoull(req.get_param_value("limit")), 1, 500);
        } catch (...) {}

        std::lock_guard<std::mutex> lock(mtx_);
        const auto events           = sim_.get_logs_since(since_id, limit);
        const std::uint64_t last_id = events.empty() ? since_id : events.back().id;
        res.set_content(nlohmann::json{{"events", events}, {"last_id", last_id}}.dump(),
                        "application/json; charset=utf-8");
    });

    // 15. POST /api/sim/reset
    http_.Post("/api/sim/reset", [this](const httplib::Request& req, httplib::Response& res) {
        set_cors_headers(res);
        bool clear_items  = false;
        bool clear_memory = true;
        if (!req.body.empty()) {
            try {
                const auto body = nlohmann::json::parse(req.body);
                if (body.is_object()) {
                    clear_items  = body.value("clear_items", false);
                    clear_memory = body.value("clear_memory", true);
                }
            } catch (...) {}
        }

        std::lock_guard<std::mutex> lock(mtx_);
        ++job_epoch_;
        job_queue_.clear();
        demo_mode_active_        = false;
        demo_inject_reject_once_ = false;
        pending_attempt_         = 1;
        pending_previous_plan_.reset();
        pending_feedback_.reset();
        next_orchestrator_time_  = 0.0;
        sim_.reset(clear_items, clear_memory);
        sim_.add_log(LogCategory::SYSTEM, LogSeverity::INFO, "Simulation zurückgesetzt",
                     "Roboter in der Küche, Personen neu gestartet.");

        res.set_content(nlohmann::json{{"ok", true}}.dump(), "application/json; charset=utf-8");
    });

    // 16. POST /api/sim/pause
    http_.Post("/api/sim/pause", [this](const httplib::Request& req, httplib::Response& res) {
        set_cors_headers(res);
        std::lock_guard<std::mutex> lock(mtx_);
        bool target_paused = !sim_.is_paused();
        if (!req.body.empty()) {
            try {
                const auto body = nlohmann::json::parse(req.body);
                if (body.is_object() && body.contains("paused") && body.at("paused").is_boolean()) {
                    target_paused = body.at("paused").get<bool>();
                }
            } catch (...) {}
        }
        sim_.set_paused(target_paused);
        res.set_content(nlohmann::json{{"paused", sim_.is_paused()}}.dump(),
                        "application/json; charset=utf-8");
    });
}

} // namespace rs
