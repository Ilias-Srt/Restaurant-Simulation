cmake_minimum_required(VERSION 3.20)
project(RestaurantSimulator VERSION 0.1.0 LANGUAGES CXX)

# ------------------------------------------------------------------------------
# Global C++20 Configuration
# ------------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Export compile_commands.json for tooling / IDE inspection
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ------------------------------------------------------------------------------
# External Dependencies via FetchContent
#   - nlohmann/json (JSON serialization & schema validation)
#   - yhirose/cpp-httplib (local HTTP server & HTTP client)
# ------------------------------------------------------------------------------
include(FetchContent)

set(JSON_BuildTests OFF CACHE BOOL "" FORCE)
set(JSON_Install OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG        v3.12.0
    GIT_SHALLOW    TRUE
)

# Keep cpp-httplib strictly header-only and free of accidental system DLL mismatches
set(HTTPLIB_COMPILE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_INSTALL OFF CACHE BOOL "" FORCE)
set(HTTPLIB_TEST OFF CACHE BOOL "" FORCE)
set(HTTPLIB_REQUIRE_OPENSSL OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_OPENSSL_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_ZLIB_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_BROTLI_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_ZSTD_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    cpp_httplib
    GIT_REPOSITORY https://github.com/yhirose/cpp-httplib.git
    GIT_TAG        v0.72.0
    GIT_SHALLOW    TRUE
)

FetchContent_MakeAvailable(nlohmann_json cpp_httplib)

# ------------------------------------------------------------------------------
# Core Header / Protocol Target (Phase 1)
# Shared by the main application and Phase 2+ unit tests.
# ------------------------------------------------------------------------------
add_library(restaurant_protocol INTERFACE)
target_include_directories(restaurant_protocol INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/backend
)
target_link_libraries(restaurant_protocol INTERFACE
    nlohmann_json::nlohmann_json
    httplib::httplib
)
target_compile_features(restaurant_protocol INTERFACE cxx_std_20)
target_compile_definitions(restaurant_protocol INTERFACE
    RS_PROJECT_ROOT="${CMAKE_CURRENT_SOURCE_DIR}"
)

if (WIN32)
    target_compile_definitions(restaurant_protocol INTERFACE
        _WIN32_WINNT=0x0A00
        NOMINMAX
        WIN32_LEAN_AND_MEAN
        NOGDI
    )
    target_link_libraries(restaurant_protocol INTERFACE
        ws2_32
        winhttp
    )
endif()

# Statically link libgcc/libstdc++ on MinGW and stage libwinpthread-1.dll for standalone runs/CTest
if (MINGW)
    target_link_options(restaurant_protocol INTERFACE
        -static-libgcc
        -static-libstdc++
    )
    get_filename_component(_mingw_bin_dir "${CMAKE_CXX_COMPILER}" DIRECTORY)
    if (EXISTS "${_mingw_bin_dir}/libwinpthread-1.dll")
        file(COPY "${_mingw_bin_dir}/libwinpthread-1.dll" DESTINATION "${CMAKE_BINARY_DIR}")
    endif()
endif()

if (MSVC)
    target_compile_options(restaurant_protocol INTERFACE /W4 /utf-8)
else()
    target_compile_options(restaurant_protocol INTERFACE -Wall -Wextra -Wpedantic)
endif()

# ------------------------------------------------------------------------------
# Phase 2 Core Library (Simulation + Deterministic 2-Stage Guardrail)
# ------------------------------------------------------------------------------
add_library(restaurant_core STATIC
    backend/types.hpp
    backend/guardrail.hpp
    backend/guardrail.cpp
    backend/simulation.hpp
    backend/simulation.cpp
)
target_link_libraries(restaurant_core PUBLIC restaurant_protocol)

# ------------------------------------------------------------------------------
# Phase 3 & 4 Agent Library (Mock Agents + OpenAI-Compatible LLM Client & Pipeline)
# ------------------------------------------------------------------------------
add_library(restaurant_agents STATIC
    backend/mock_agents.hpp
    backend/mock_agents.cpp
    backend/llm_client.hpp
    backend/llm_client.cpp
    backend/agent_pipeline.hpp
    backend/agent_pipeline.cpp
)
target_link_libraries(restaurant_agents PUBLIC restaurant_core)

# ------------------------------------------------------------------------------
# Main Application Target (Complete Phase 1–4 Application)
# ------------------------------------------------------------------------------
add_executable(RestaurantSimulator
    main.cpp
    backend/server.hpp
    backend/server.cpp
)
target_link_libraries(RestaurantSimulator PRIVATE restaurant_agents)

# ------------------------------------------------------------------------------
# Testing Setup (Phase 2 Guardrail/Physics + Phase 4 LLM Pipeline HTTP Tests)
# ------------------------------------------------------------------------------
enable_testing()
add_executable(guardrail_tests
    tests/guardrail_tests.cpp
)
target_link_libraries(guardrail_tests PRIVATE restaurant_core)
add_test(NAME GuardrailAndPhysicsTests COMMAND guardrail_tests)

add_executable(agent_pipeline_tests
    tests/agent_pipeline_tests.cpp
)
target_link_libraries(agent_pipeline_tests PRIVATE restaurant_agents)
add_test(NAME AgentPipelineHttpTests COMMAND agent_pipeline_tests)
