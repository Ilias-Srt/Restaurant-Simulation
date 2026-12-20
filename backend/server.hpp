#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <httplib.h>

#include "agent_pipeline.hpp"
#include "llm_client.hpp"
#include "mock_agents.hpp"
#include "simulation.hpp"
#include "types.hpp"

namespace rs {

// Local HTTP REST server + 20 Hz simulation loop + asynchronous hierarchical agent worker.
// Thread-safe:
//  - sim_thread_ ticks the 20 Hz world & Runtime Safety Shield without ever blocking on LLM I/O.
//  - agent_thread_ runs stateless Supervisor & Planner HTTP calls off-mutex and validates all
//    results deterministically under mtx_ using epoch cancellation guards.
class RestaurantServer {
public:
    explicit RestaurantServer(int port = constants::DEFAULT_SERVER_PORT);
    ~RestaurantServer();

    RestaurantServer(const RestaurantServer&)            = delete;
    RestaurantServer& operator=(const RestaurantServer&) = delete;

    // Starts simulation & agent threads and begins listening (blocking).
    bool run_blocking();

    // Starts simulation, agent, and HTTP threads asynchronously (useful for tests).
    bool start_async();

    // Stops HTTP server and joins all worker threads cleanly.
    void stop();

    [[nodiscard]] int port() const { return port_; }

private:
    enum class AgentJobType {
        SUPERVISOR_COMMAND,
        SUPERVISOR_CARGO_UPDATE,
        PLANNER_STEP
    };

    struct AgentJob {
        AgentJobType                   type          = AgentJobType::SUPERVISOR_COMMAND;
        std::uint64_t                  epoch         = 0;
        LlmConfig                      config;
        WorldPerception                perception;
        // For SUPERVISOR_COMMAND
        std::string                    user_command;
        std::string                    mission_id;
        // For SUPERVISOR_CARGO_UPDATE
        MissionPlan                    mission_snapshot;
        int                            completed_pickup_index = -1;
        CargoItem                      sensed_item;
        // For PLANNER_STEP
        MissionStep                    active_step;
        int                            step_index               = -1;
        int                            attempt                  = 1;
        std::optional<ActionPlan>      previous_plan;
        std::optional<GuardrailResult> rejection_feedback;
        bool                           inject_demo_violation    = false;
    };

    void register_routes();
    void sim_loop();
    void agent_worker_loop();
    void tick_orchestrator_locked();

    void enqueue_job_locked(AgentJob job);
    [[nodiscard]] bool is_agent_busy_locked() const { return in_flight_epoch_ == job_epoch_; }

    // Async job result handlers (called under mtx_ only if job.epoch == job_epoch_)
    void handle_supervisor_command_result_locked(const AgentJob& job, const SupervisorCallResult& res);
    void handle_cargo_update_result_locked(const AgentJob& job, const CargoUpdateResult& res);
    void handle_planner_result_locked(const AgentJob& job, const PlannerCallResult& res);

    // Demo scenario & validated mission installation
    void start_demo_scenario_locked();
    void install_validated_mission_locked(
        const MissionValidationResult& val,
        bool is_demo,
        long long latency_ms);

    [[nodiscard]] std::string load_frontend_html() const;
    static void set_cors_headers(httplib::Response& res);

    int                port_;
    httplib::Server    http_;
    mutable std::mutex mtx_;

    RestaurantSimulation sim_;
    std::atomic<bool>    running_{false};
    std::thread          sim_thread_;
    std::thread          agent_thread_;
    std::thread          http_thread_;

    // Async agent worker queue (protected by mtx_)
    std::condition_variable job_cv_;
    std::deque<AgentJob>    job_queue_;
    std::uint64_t           job_epoch_       = 1;
    std::uint64_t           in_flight_epoch_ = 0;

    // Orchestrator state (protected by mtx_)
    std::uint64_t                  next_request_id_          = 1;
    std::uint64_t                  next_mission_id_          = 1;
    int                            pending_attempt_          = 1;
    std::optional<ActionPlan>      pending_previous_plan_;
    std::optional<GuardrailResult> pending_feedback_;
    double                         next_orchestrator_time_   = 0.0;
    bool                           demo_mode_active_         = false;
    bool                           demo_inject_reject_once_  = false;
};

} // namespace rs
