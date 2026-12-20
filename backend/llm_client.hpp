#pragma once

#include <optional>
#include <string>
#include <string_view>

#include <nlohmann/json.hpp>

#include "types.hpp"

namespace rs {

struct ParsedUrl {
    bool        valid    = false;
    bool        is_https = false;
    std::string host;
    int         port     = 80;
    std::string path;
};

struct LlmChatResult {
    bool           ok          = false;
    int            http_status = 0;
    long long      latency_ms  = 0;
    std::string    raw_content;
    nlohmann::json parsed_json;
    std::string    error;
};

// Standardized stateless OpenAI-compatible `/v1/chat/completions` client.
// Supports local HTTP (e.g. Ollama at http://localhost:11434/v1) and HTTPS Cloud APIs
// (e.g. OpenAI / Gemini OpenAI-compatible endpoints) via native WinHTTP on Windows.
class LlmClient {
public:
    // Parses base_url and appends `/chat/completions` cleanly (handling trailing slashes).
    [[nodiscard]] static ParsedUrl resolve_chat_completions_url(std::string_view base_url);

    // Extracts the first balanced top-level JSON object `{ ... }` from LLM text
    // (handles plain JSON, markdown ```json ... ``` blocks, or stray wrapper text).
    [[nodiscard]] static std::optional<nlohmann::json> extract_json_object(std::string_view text);

    // Sends a stateless chat completion request expecting a strict JSON object response.
    // Set fast_planner_mode = true for frequent 1m local Planner steps (uses minimal thinking budget).
    [[nodiscard]] static LlmChatResult chat_completion_json(
        const LlmConfig& config,
        const std::string& system_prompt,
        const std::string& user_payload_json,
        int max_tokens = 384,
        bool fast_planner_mode = false);

    // Lightweight reachability / authentication check against the configured endpoint.
    [[nodiscard]] static LlmChatResult test_connection(const LlmConfig& config);

private:
    struct HttpPostResponse {
        bool        transport_ok = false;
        int         status_code  = 0;
        std::string body;
        std::string error;
    };

    [[nodiscard]] static HttpPostResponse http_post_json(
        const ParsedUrl& url,
        const std::string& json_body,
        const std::string& api_key,
        int timeout_ms);
};

} // namespace rs
