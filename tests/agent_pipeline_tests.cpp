#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <httplib.h>

#include "backend/agent_pipeline.hpp"
#include "backend/guardrail.hpp"
#include "backend/llm_client.hpp"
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

nlohmann::json wrap_openai_response(const std::string& content) {
    return nlohmann::json{
        {"id", "chatcmpl-test"},
        {"object", "chat.completion"},
        {"choices", nlohmann::json::array({
            {
                {"index", 0},
                {"message", {{"role", "assistant"}, {"content", content}}},
                {"finish_reason", "stop"}
            }
        })}
    };
}

// Lightweight local mock OpenAI-compatible HTTP server bound to an ephemeral port
struct LocalFakeOpenAiServer {
    httplib::Server server;
    std::thread     thread;
    int             port = 0;

    void start() {
        port   = server.bind_to_any_port("127.0.0.1");
        thread = std::thread([this]() { server.listen_after_bind(); });
        for (int i = 0; i < 100 && !server.is_running(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    void stop() {
        server.stop();
        if (thread.joinable()) thread.join();
    }

    ~LocalFakeOpenAiServer() { stop(); }
};

// =============================================================================
// 1. URL Resolution & Robust JSON Extraction Tests
// =============================================================================

void test_url_resolution() {
    {
        const auto u = rs::LlmClient::resolve_chat_completions_url("http://localhost:11434/v1");
        CHECK(u.valid);
        CHECK(!u.is_https);
        CHECK(u.host == "localhost");
        CHECK(u.port == 11434);
        CHECK(u.path == "/v1/chat/completions");
    }
    {
        const auto u = rs::LlmClient::resolve_chat_completions_url("https://api.openai.com/v1/");
        CHECK(u.valid);
        CHECK(u.is_https);
        CHECK(u.host == "api.openai.com");
        CHECK(u.port == 443);
        CHECK(u.path == "/v1/chat/completions");
    }
    {
        const auto u = rs::LlmClient::resolve_chat_completions_url(
            "https://generativelanguage.googleapis.com/v1beta/openai");
        CHECK(u.valid);
        CHECK(u.is_https);
        CHECK(u.path == "/v1beta/openai/chat/completions");
    }
    {
        const auto u = rs::LlmClient::resolve_chat_completions_url("http://127.0.0.1:8080/v1/chat/completions");
        CHECK(u.valid);
        CHECK(u.path == "/v1/chat/completions");
    }
    {
        const auto u = rs::LlmClient::resolve_chat_completions_url("invalid-url");
        CHECK(!u.valid);
    }
}

void test_json_extraction() {
    // Plain JSON
    {
        const auto j = rs::LlmClient::extract_json_object(R"({"status":"PLANNABLE","steps":[]})");
        CHECK(j.has_value());
        CHECK(j->at("status") == "PLANNABLE");
    }
    // Markdown fenced JSON with escaped braces in strings
    {
        const std::string fenced =
            "Hier ist das JSON:\n```json\n{\"status\":\"PLANNABLE\",\"note\":\"test } ok\",\"steps\":[]}\n```\nDanke!";
        const auto j = rs::LlmClient::extract_json_object(fenced);
        CHECK(j.has_value());
        CHECK(j->at("note") == "test } ok");
    }
    // Plain chatbot text without JSON -> rejected
    {
        const auto j = rs::LlmClient::extract_json_object("10 mal 10 ist 100.");
        CHECK(!j.has_value());
    }
}

// =============================================================================
// 2. End-to-End HTTP Tests Against Real OpenAI-Compatible Endpoint
// =============================================================================

void test_http_supervisor_and_anti_chatbot() {
    LocalFakeOpenAiServer fake;
    std::string seen_auth;

    fake.server.Post("/v1/chat/completions", [&](const httplib::Request& req, httplib::Response& res) {
        seen_auth = req.get_header_value("Authorization");
        const auto body = nlohmann::json::parse(req.body);
        const auto user_payload = nlohmann::json::parse(body.at("messages").at(1).at("content").get<std::string>());
        const std::string cmd = user_payload.value("user_command", "");

        if (cmd.find("10 mal 10") != std::string::npos) {
            // Simulate a misbehaving LLM trying to answer like a chatbot!
            res.set_content(wrap_openai_response("10 mal 10 ist natürlich 100!").dump(), "application/json");
            return;
        }
        if (cmd.find("Wetter") != std::string::npos) {
            const nlohmann::json rej = {{"status", "UNPLANNABLE"}, {"error_code", "OFF_TOPIC"}, {"steps", nlohmann::json::array()}};
            res.set_content(wrap_openai_response(rej.dump()).dump(), "application/json");
            return;
        }
        // Valid dynamic item mission wrapped in markdown code fences (testing small-model robustness!)
        const std::string valid_fenced = R"(```json
{
  "status": "PLANNABLE",
  "error_code": "NONE",
  "steps": [
    {"action": "GOTO", "target_id": "kitchen", "priority": "HIGH"},
    {"action": "PICKUP", "target_id": "kitchen", "priority": "HIGH", "item_name": "Eiskaffee", "inferred_physics_tags": ["TIME_CRITICAL", "SPILL_SENSITIVE"]},
    {"action": "GOTO", "target_id": "table_4", "priority": "HIGH"},
    {"action": "DELIVER", "target_id": "table_4", "priority": "HIGH", "item_name": "Eiskaffee"}
  ]
}
```)";
        res.set_content(wrap_openai_response(valid_fenced).dump(), "application/json");
    });
    fake.start();

    rs::LlmConfig cfg;
    cfg.mode     = rs::LlmMode::OPENAI_COMPATIBLE;
    cfg.base_url = "http://127.0.0.1:" + std::to_string(fake.port) + "/v1";
    cfg.model    = "qwen2.5:3b";
    cfg.api_key  = "test-secret-key";

    rs::RestaurantSimulation sim;
    const auto perception = sim.build_perception();

    // Case A: Misbehaving chatbot reply "100" -> strictly discarded by Scope-Guardrail!
    {
        const auto res = rs::AgentPipeline::run_supervisor_command(cfg, "Was ist 10 mal 10?", perception, "m1");
        CHECK(seen_auth == "Bearer test-secret-key");
        CHECK(!res.validation.valid);
        CHECK(res.validation.ui_message.find("100") == std::string::npos);
        CHECK(!res.validation.plan.has_value());
    }

    // Case B: Proper UNPLANNABLE / OFF_TOPIC JSON -> rejected with OFF_TOPIC
    {
        const auto res = rs::AgentPipeline::run_supervisor_command(cfg, "Wie ist das Wetter?", perception, "m2");
        CHECK(res.transport_ok);
        CHECK(!res.validation.valid);
        CHECK(res.validation.error_code == rs::MissionErrorCode::OFF_TOPIC);
    }

    // Case C: Valid fenced JSON with dynamic item "Eiskaffee" -> accepted!
    {
        const auto res = rs::AgentPipeline::run_supervisor_command(cfg, "Bring den Eiskaffee zu Tisch 4", perception, "m3");
        CHECK(res.transport_ok);
        CHECK(res.validation.valid);
        CHECK(res.validation.plan.has_value());
        CHECK(res.validation.plan->steps.size() == 4);
        CHECK(res.validation.plan->steps[1].item_name == "Eiskaffee");
        CHECK(res.validation.plan->steps[1].inferred_physics_tags.size() == 2);
    }
}

void test_http_planner_3_attempt_correction_and_safe_abort() {
    LocalFakeOpenAiServer fake;
    std::atomic<bool> saw_feedback_on_attempt2{false};
    std::atomic<bool> force_always_bad{false};

    fake.server.Post("/v1/chat/completions", [&](const httplib::Request& req, httplib::Response& res) {
        const auto body = nlohmann::json::parse(req.body);
        const auto user_payload = nlohmann::json::parse(body.at("messages").at(1).at("content").get<std::string>());
        const int attempt = user_payload.value("attempt", 1);

        if (force_always_bad.load()) {
            // Always propose a path colliding with table_3 at (7.5, 6.0)
            const nlohmann::json bad = {
                {"waypoints", {{{"x", 11.5}, {"y", 6.0}}}},
                {"target_speed_mps", 0.4}
            };
            res.set_content(wrap_openai_response(bad.dump()).dump(), "application/json");
            return;
        }

        if (attempt == 1) {
            // Naively proposes 1.40 m/s for TIME_CRITICAL + SPILL_SENSITIVE soup -> Guardrail REJECTS!
            const nlohmann::json risky = {
                {"waypoints", {{{"x", 6.0}, {"y", 6.0}}}},
                {"target_speed_mps", 1.4}
            };
            res.set_content(wrap_openai_response(risky.dump()).dump(), "application/json");
        } else {
            // Verify the exact Guardrail feedback arrived in the Attempt 2 HTTP request!
            if (user_payload.contains("rejection_feedback") &&
                user_payload.at("rejection_feedback").is_object()) {
                const auto& fb = user_payload.at("rejection_feedback");
                if (std::abs(fb.value("effective_max_speed_mps", 0.0) - 0.4) < 1e-6 &&
                    fb.contains("violations") && !fb.at("violations").empty() &&
                    fb.at("violations").at(0).value("code", "") == "SPEED_EXCEEDS_CARGO_LIMIT") {
                    saw_feedback_on_attempt2.store(true);
                }
            }
            // Corrected safe plan at 0.40 m/s
            const nlohmann::json fixed = {
                {"waypoints", {{{"x", 6.0}, {"y", 6.0}}}},
                {"target_speed_mps", 0.4}
            };
            res.set_content(wrap_openai_response(fixed.dump()).dump(), "application/json");
        }
    });
    fake.start();

    rs::LlmConfig cfg;
    cfg.mode     = rs::LlmMode::OLLAMA;
    cfg.base_url = "http://127.0.0.1:" + std::to_string(fake.port) + "/v1";
    cfg.model    = "qwen2.5:3b";

    rs::RestaurantSimulation sim;
    sim.set_persons({});
    sim.set_robot_pose(2.0, 6.0);
    sim.place_world_item("Heiße Suppe", "kitchen",
                         {rs::PhysicsTag::TIME_CRITICAL, rs::PhysicsTag::SPILL_SENSITIVE});
    CHECK(sim.execute_pickup("kitchen", "Heiße Suppe", {}, "table_3").ok);

    rs::MissionStep step;
    step.step_id   = 3;
    step.action    = rs::MissionActionType::GOTO;
    step.target_id = "table_3";
    step.priority  = rs::Priority::HIGH;

    // Run real 3-attempt correction loop: Attempt 1 rejected -> Attempt 2 receives feedback & succeeds!
    std::optional<rs::ActionPlan>      prev_plan;
    std::optional<rs::GuardrailResult> feedback;
    bool approved = false;
    int  attempts_used = 0;

    for (int attempt = 1; attempt <= rs::constants::MAX_PLANNING_RETRIES; ++attempt) {
        attempts_used = attempt;
        const auto p_res = rs::AgentPipeline::run_planner_step(
            cfg, step, sim.build_perception(), attempt, prev_plan, feedback, false);
        CHECK(p_res.ok && p_res.plan.has_value());
        const auto g_res = sim.submit_action_plan(*p_res.plan);
        if (g_res.approved) {
            approved = true;
            break;
        }
        prev_plan = p_res.plan;
        feedback  = g_res;
    }

    CHECK(approved);
    CHECK(attempts_used == 2);
    CHECK(saw_feedback_on_attempt2.load());
    CHECK(sim.robot().status == rs::RobotStatus::MOVING);

    // Now test safe abort after 3 consecutive Guardrail rejections
    sim.cancel_active_mission("Reset for abort test");
    force_always_bad.store(true);
    step.target_id = "table_4";
    prev_plan.reset();
    feedback.reset();

    bool approved_bad = false;
    for (int attempt = 1; attempt <= rs::constants::MAX_PLANNING_RETRIES; ++attempt) {
        const auto p_res = rs::AgentPipeline::run_planner_step(
            cfg, step, sim.build_perception(), attempt, prev_plan, feedback, false);
        CHECK(p_res.ok && p_res.plan.has_value());
        const auto g_res = sim.submit_action_plan(*p_res.plan);
        if (g_res.approved) {
            approved_bad = true;
            break;
        }
        prev_plan = p_res.plan;
        feedback  = g_res;
    }
    CHECK(!approved_bad);
    CHECK(sim.robot().status == rs::RobotStatus::IDLE); // Safely stayed halted!
}

void test_http_cargo_sensor_update_and_ping() {
    LocalFakeOpenAiServer fake;
    fake.server.Post("/v1/chat/completions", [](const httplib::Request& req, httplib::Response& res) {
        const auto body = nlohmann::json::parse(req.body);
        const auto user_payload = nlohmann::json::parse(body.at("messages").at(1).at("content").get<std::string>());

        if (user_payload.value("ping", false)) {
            res.set_content(wrap_openai_response(R"({"ok":true})").dump(), "application/json");
            return;
        }

        CHECK(user_payload.value("trigger", "") == "CARGO_SENSOR_UPDATE");
        // Supervisor elevates remaining delivery to HIGH priority
        const nlohmann::json updated = {
            {"status", "PLANNABLE"},
            {"error_code", "NONE"},
            {"steps", {
                {{"action", "GOTO"}, {"target_id", "table_3"}, {"priority", "HIGH"}},
                {{"action", "DELIVER"}, {"target_id", "table_3"}, {"priority", "HIGH"}, {"item_name", "Heiße Suppe"}}
            }}
        };
        res.set_content(wrap_openai_response(updated.dump()).dump(), "application/json");
    });
    fake.start();

    rs::LlmConfig cfg;
    cfg.mode     = rs::LlmMode::OLLAMA;
    cfg.base_url = "http://127.0.0.1:" + std::to_string(fake.port) + "/v1";
    cfg.model    = "qwen2.5:3b";

    // Connection ping succeeds
    const auto ping = rs::LlmClient::test_connection(cfg);
    CHECK(ping.ok);
    CHECK(ping.http_status == 200);

    // Cargo sensor re-evaluation elevates NORMAL delivery -> HIGH via LLM
    rs::RestaurantSimulation sim;
    rs::MissionPlan mission;
    mission.mission_id       = "m_cargo";
    mission.original_command = "Bring die Suppe zu Tisch 3";
    mission.status           = rs::MissionPlanStatus::PLANNABLE;
    mission.steps            = {
        rs::MissionStep{1, rs::MissionActionType::PICKUP, "kitchen", rs::Priority::NORMAL, "Heiße Suppe", {rs::PhysicsTag::STANDARD}, "", 0.0, rs::StepState::COMPLETED},
        rs::MissionStep{2, rs::MissionActionType::GOTO, "table_3", rs::Priority::NORMAL, "", {}, "", 0.0, rs::StepState::PENDING},
        rs::MissionStep{3, rs::MissionActionType::DELIVER, "table_3", rs::Priority::NORMAL, "Heiße Suppe", {}, "", 0.0, rs::StepState::PENDING}
    };

    rs::CargoItem sensed{"item_1", "Heiße Suppe", {rs::PhysicsTag::TIME_CRITICAL, rs::PhysicsTag::SPILL_SENSITIVE}, "kitchen", "table_3", rs::CargoSource::PREPLACED_SENSOR, 1.0};
    const auto upd = rs::AgentPipeline::run_supervisor_cargo_update(cfg, mission, 0, sensed, sim.build_perception());
    CHECK(upd.updated);
    CHECK(upd.used_llm);
    CHECK(upd.updated_remaining_steps.size() == 2);
    CHECK(upd.updated_remaining_steps[0].priority == rs::Priority::HIGH);
    CHECK(upd.updated_remaining_steps[1].priority == rs::Priority::HIGH);
}

} // namespace

int main() {
    run_test("LlmClient: URL Resolution (Ollama / OpenAI / Gemini)", test_url_resolution);
    run_test("LlmClient: Robust JSON Extraction & Plain-Text Rejection", test_json_extraction);
    run_test("AgentPipeline HTTP: Supervisor, Bearer Auth & Anti-Chatbot", test_http_supervisor_and_anti_chatbot);
    run_test("AgentPipeline HTTP: Planner 3-Attempt Correction Loop & Safe Abort", test_http_planner_3_attempt_correction_and_safe_abort);
    run_test("AgentPipeline HTTP: Cargo Sensor Update & Connection Ping", test_http_cargo_sensor_update_and_ping);

    std::cout << "\nSummary: " << g_passed << " passed, " << g_failed << " failed.\n";
    return g_failed == 0 ? 0 : 1;
}
