#include "llm_client.hpp"

#include <chrono>
#include <sstream>

#ifdef _WIN32
#include <windows.h>
#include <winhttp.h>
#else
#include <httplib.h>
#endif

namespace rs {

namespace {

#ifdef _WIN32
std::wstring utf8_to_wide(std::string_view s) {
    if (s.empty()) return {};
    const int needed = MultiByteToWideChar(
        CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    if (needed <= 0) return {};
    std::wstring out(static_cast<std::size_t>(needed), L'\0');
    MultiByteToWideChar(
        CP_UTF8, 0, s.data(), static_cast<int>(s.size()), out.data(), needed);
    return out;
}

std::string format_win32_error(DWORD code) {
    std::ostringstream oss;
    oss << "WinHTTP-Fehler " << code;
    if (code == ERROR_WINHTTP_CANNOT_CONNECT)      oss << " (Verbindung abgelehnt / Server nicht erreichbar)";
    else if (code == ERROR_WINHTTP_TIMEOUT)        oss << " (Zeitüberschreitung / Timeout)";
    else if (code == ERROR_WINHTTP_NAME_NOT_RESOLVED) oss << " (Hostname konnte nicht aufgelöst werden)";
    else if (code == ERROR_WINHTTP_SECURE_FAILURE) oss << " (TLS/HTTPS-Zertifikatsfehler)";
    return oss.str();
}
#endif

} // namespace

// =============================================================================
// URL Resolution & Robust JSON Extraction
// =============================================================================

ParsedUrl LlmClient::resolve_chat_completions_url(std::string_view base_url) {
    ParsedUrl out;
    std::string url = detail::trim_copy(base_url);
    if (url.empty()) return out;

    if (url.rfind("https://", 0) == 0) {
        out.is_https = true;
        out.port     = 443;
        url          = url.substr(8);
    } else if (url.rfind("http://", 0) == 0) {
        out.is_https = false;
        out.port     = 80;
        url          = url.substr(7);
    } else {
        return out;
    }

    std::string authority;
    std::string path;
    const std::size_t slash_pos = url.find('/');
    if (slash_pos == std::string::npos) {
        authority = url;
        path      = "/v1";
    } else {
        authority = url.substr(0, slash_pos);
        path      = url.substr(slash_pos);
    }

    // Parse host[:port]
    const std::size_t colon_pos = authority.rfind(':');
    if (colon_pos != std::string::npos && authority.find(']') == std::string::npos) {
        out.host = authority.substr(0, colon_pos);
        try {
            out.port = std::stoi(authority.substr(colon_pos + 1));
        } catch (...) {
            return out;
        }
    } else {
        out.host = authority;
    }

    if (out.host.empty() || out.port <= 0 || out.port > 65535) {
        return out;
    }

    // Normalize path and ensure it ends with /chat/completions
    while (!path.empty() && path.back() == '/') {
        path.pop_back();
    }
    const std::string suffix = "/chat/completions";
    if (path.size() < suffix.size() ||
        path.compare(path.size() - suffix.size(), suffix.size(), suffix) != 0) {
        path += suffix;
    }
    if (path.empty() || path.front() != '/') {
        path = "/" + path;
    }

    out.path  = std::move(path);
    out.valid = true;
    return out;
}

std::optional<nlohmann::json> LlmClient::extract_json_object(std::string_view text) {
    const std::string trimmed = detail::trim_copy(text);
    if (trimmed.empty()) return std::nullopt;

    // 1. Fast path: entire response is valid JSON object
    try {
        auto j = nlohmann::json::parse(trimmed);
        if (j.is_object()) return j;
    } catch (...) {
        // Fall through to balanced-brace extraction
    }

    // 2. Scan for the first balanced top-level `{ ... }` respecting JSON strings & escapes
    std::size_t start = trimmed.find('{');
    while (start != std::string::npos) {
        int  depth     = 0;
        bool in_string = false;
        bool escaped   = false;

        for (std::size_t i = start; i < trimmed.size(); ++i) {
            const char c = trimmed[i];
            if (in_string) {
                if (escaped) {
                    escaped = false;
                } else if (c == '\\') {
                    escaped = true;
                } else if (c == '"') {
                    in_string = false;
                }
                continue;
            }
            if (c == '"') {
                in_string = true;
            } else if (c == '{') {
                ++depth;
            } else if (c == '}') {
                --depth;
                if (depth == 0) {
                    const std::string slice = trimmed.substr(start, i - start + 1);
                    try {
                        auto j = nlohmann::json::parse(slice);
                        if (j.is_object()) return j;
                    } catch (...) {
                        // Try next `{` if this slice wasn't valid JSON
                    }
                    break;
                }
            }
        }
        start = trimmed.find('{', start + 1);
    }

    return std::nullopt;
}

// =============================================================================
// Transport Layer (WinHTTP on Windows for HTTP + HTTPS; cpp-httplib elsewhere)
// =============================================================================

LlmClient::HttpPostResponse LlmClient::http_post_json(
    const ParsedUrl& url,
    const std::string& json_body,
    const std::string& api_key,
    int timeout_ms)
{
    HttpPostResponse resp;

#ifdef _WIN32
    HINTERNET h_session = WinHttpOpen(
        L"RestaurantSimulator/1.0",
        WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
        WINHTTP_NO_PROXY_NAME,
        WINHTTP_NO_PROXY_BYPASS,
        0);
    if (!h_session) {
        resp.error = format_win32_error(GetLastError());
        return resp;
    }

    const int connect_to = std::min(timeout_ms, 10000);
    WinHttpSetTimeouts(h_session, connect_to, connect_to, timeout_ms, timeout_ms);

    const std::wstring w_host = utf8_to_wide(url.host);
    const std::wstring w_path = utf8_to_wide(url.path);

    HINTERNET h_connect = WinHttpConnect(
        h_session, w_host.c_str(), static_cast<INTERNET_PORT>(url.port), 0);
    if (!h_connect) {
        resp.error = format_win32_error(GetLastError());
        WinHttpCloseHandle(h_session);
        return resp;
    }

    const DWORD flags = url.is_https ? WINHTTP_FLAG_SECURE : 0;
    HINTERNET h_request = WinHttpOpenRequest(
        h_connect, L"POST", w_path.c_str(), nullptr,
        WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, flags);
    if (!h_request) {
        resp.error = format_win32_error(GetLastError());
        WinHttpCloseHandle(h_connect);
        WinHttpCloseHandle(h_session);
        return resp;
    }

    std::wstring headers = L"Content-Type: application/json; charset=utf-8\r\nAccept: application/json\r\n";
    if (!api_key.empty()) {
        headers += L"Authorization: Bearer " + utf8_to_wide(api_key) + L"\r\n";
    }

    const BOOL sent = WinHttpSendRequest(
        h_request,
        headers.c_str(),
        static_cast<DWORD>(headers.size()),
        const_cast<char*>(json_body.data()),
        static_cast<DWORD>(json_body.size()),
        static_cast<DWORD>(json_body.size()),
        0);
    if (!sent) {
        resp.error = format_win32_error(GetLastError());
        WinHttpCloseHandle(h_request);
        WinHttpCloseHandle(h_connect);
        WinHttpCloseHandle(h_session);
        return resp;
    }

    if (!WinHttpReceiveResponse(h_request, nullptr)) {
        resp.error = format_win32_error(GetLastError());
        WinHttpCloseHandle(h_request);
        WinHttpCloseHandle(h_connect);
        WinHttpCloseHandle(h_session);
        return resp;
    }

    DWORD status_code = 0;
    DWORD status_size = sizeof(status_code);
    if (WinHttpQueryHeaders(
            h_request,
            WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
            WINHTTP_HEADER_NAME_BY_INDEX,
            &status_code,
            &status_size,
            WINHTTP_NO_HEADER_INDEX)) {
        resp.status_code = static_cast<int>(status_code);
    }

    std::string body_buf;
    DWORD avail = 0;
    while (WinHttpQueryDataAvailable(h_request, &avail) && avail > 0) {
        std::string chunk(avail, '\0');
        DWORD read = 0;
        if (!WinHttpReadData(h_request, chunk.data(), avail, &read) || read == 0) {
            break;
        }
        chunk.resize(read);
        body_buf += chunk;
    }

    WinHttpCloseHandle(h_request);
    WinHttpCloseHandle(h_connect);
    WinHttpCloseHandle(h_session);

    resp.transport_ok = true;
    resp.body         = std::move(body_buf);
    return resp;
#else
    if (url.is_https) {
        resp.error = "HTTPS erfordert OpenSSL-Support auf Nicht-Windows-Plattformen.";
        return resp;
    }
    httplib::Client cli(url.host, url.port);
    const int sec = std::max(1, timeout_ms / 1000);
    cli.set_connection_timeout(std::min(sec, 10), 0);
    cli.set_read_timeout(sec, 0);
    cli.set_write_timeout(sec, 0);

    httplib::Headers hdrs;
    if (!api_key.empty()) {
        hdrs.emplace("Authorization", "Bearer " + api_key);
    }
    const auto res = cli.Post(url.path, hdrs, json_body, "application/json; charset=utf-8");
    if (!res) {
        resp.error = "HTTP-Transportfehler (Server nicht erreichbar oder Timeout).";
        return resp;
    }
    resp.transport_ok = true;
    resp.status_code  = res->status;
    resp.body         = res->body;
    return resp;
#endif
}

// =============================================================================
// OpenAI-Compatible `/v1/chat/completions` JSON Call
// =============================================================================

LlmChatResult LlmClient::chat_completion_json(
    const LlmConfig& config,
    const std::string& system_prompt,
    const std::string& user_payload_json,
    int max_tokens,
    bool fast_planner_mode)
{
    LlmChatResult result;
    const auto t0 = std::chrono::steady_clock::now();

    const ParsedUrl url = resolve_chat_completions_url(config.base_url);
    if (!url.valid) {
        result.error = "Ungültige LLM Base-URL: '" + config.base_url + "'";
        return result;
    }
    if (config.model.empty()) {
        result.error = "Kein LLM-Modell konfiguriert.";
        return result;
    }

    const bool is_gemini_endpoint =
        (url.host.find("generativelanguage.googleapis.com") != std::string::npos);
    const bool is_gemini_25_flash =
        is_gemini_endpoint && (config.model.find("gemini-2.5-flash") != std::string::npos);
    const bool is_gemini_3_family =
        is_gemini_endpoint && (config.model.find("gemini-3") != std::string::npos);

    auto build_request_body = [&](bool include_response_format, bool include_reasoning_effort) {
        const int effective_max_tokens =
            (config.mode == LlmMode::OLLAMA) ? max_tokens : std::max(max_tokens, 1024);

        nlohmann::json body = {
            {"model", config.model},
            {"temperature", config.temperature},
            {"max_tokens", effective_max_tokens},
            {"stream", false},
            {"messages", nlohmann::json::array({
                {{"role", "system"}, {"content", system_prompt}},
                {{"role", "user"},   {"content", user_payload_json}}
            })}
        };
        if (config.mode == LlmMode::OLLAMA) {
            body["keep_alive"] = "15m";
        }
        if (include_reasoning_effort) {
            // Planner uses minimal/none for <500ms hops; Supervisor uses "low" so it accurately optimizes routes!
            if (is_gemini_25_flash) {
                body["reasoning_effort"] = fast_planner_mode ? "none" : "low";
            } else {
                body["reasoning_effort"] = fast_planner_mode ? "minimal" : "low";
            }
        }
        if (include_response_format) {
            body["response_format"] = {{"type", "json_object"}};
        }
        return body.dump();
    };

    bool use_resp_fmt     = true;
    bool use_low_thinking = (is_gemini_25_flash || is_gemini_3_family);
    HttpPostResponse http = http_post_json(
        url, build_request_body(use_resp_fmt, use_low_thinking), config.api_key, config.timeout_ms);

    // Fallback: retry without optional parameters if the server rejects them with HTTP 400
    if (http.transport_ok && http.status_code == 400 &&
        (http.body.find("response_format") != std::string::npos ||
         http.body.find("reasoning_effort") != std::string::npos)) {
        if (http.body.find("response_format") != std::string::npos)  use_resp_fmt     = false;
        if (http.body.find("reasoning_effort") != std::string::npos) use_low_thinking = false;
        http = http_post_json(
            url, build_request_body(use_resp_fmt, use_low_thinking), config.api_key, config.timeout_ms);
    }

    const auto t1     = std::chrono::steady_clock::now();
    result.latency_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();

    if (!http.transport_ok) {
        result.error = http.error;
        return result;
    }

    result.http_status = http.status_code;
    if (http.status_code < 200 || http.status_code >= 300) {
        std::string snippet = http.body.substr(0, 220);
        result.error = "LLM HTTP-Status " + std::to_string(http.status_code) +
                       (snippet.empty() ? "" : (": " + snippet));
        return result;
    }

    try {
        const auto envelope = nlohmann::json::parse(http.body);
        if (!envelope.is_object() ||
            !envelope.contains("choices") ||
            !envelope.at("choices").is_array() ||
            envelope.at("choices").empty()) {
            result.error = "LLM-Antwort enthält kein gültiges 'choices'-Array.";
            return result;
        }

        const auto& msg = envelope.at("choices").at(0).at("message");
        if (!msg.contains("content") || !msg.at("content").is_string()) {
            result.error = "LLM-Antwort enthält keinen Text in choices[0].message.content.";
            return result;
        }
        result.raw_content = msg.at("content").get<std::string>();
    } catch (const std::exception& ex) {
        result.error = std::string("Fehler beim Parsen des OpenAI-Response-Envelopes: ") + ex.what();
        return result;
    }

    auto extracted = extract_json_object(result.raw_content);
    if (!extracted) {
        result.error = "LLM-Antwort enthielt kein gültiges JSON-Objekt.";
        return result;
    }

    result.parsed_json = std::move(*extracted);
    result.ok          = true;
    return result;
}

LlmChatResult LlmClient::test_connection(const LlmConfig& config) {
    if (config.mode == LlmMode::MOCK) {
        LlmChatResult ok;
        ok.ok          = true;
        ok.http_status = 200;
        ok.latency_ms  = 0;
        ok.parsed_json = {{"status", "ok"}, {"mode", "MOCK"}};
        return ok;
    }

    const std::string sys =
        "Respond strictly with a valid JSON object: {\"ok\": true}. No extra text.";
    const std::string usr = "{\"ping\": true}";
    return chat_completion_json(config, sys, usr);
}

} // namespace rs
