#include <csignal>
#include <iostream>
#include <string>

#include "backend/server.hpp"

namespace {

rs::RestaurantServer* g_server = nullptr;

void handle_signal(int) {
    if (g_server) {
        g_server->stop();
    }
}

} // namespace

int main(int argc, char* argv[]) {
    int port = rs::constants::DEFAULT_SERVER_PORT;
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--port") {
            try {
                port = std::stoi(argv[i + 1]);
            } catch (...) {
                std::cerr << "Ungültiger Port-Parameter, verwende Standard-Port " << port << ".\n";
            }
        }
    }

    rs::RestaurantServer server(port);
    g_server = &server;
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    if (!server.run_blocking()) {
        std::cerr << "[RestaurantSimulator] Fehler beim Starten des HTTP-Servers auf Port " << port << ".\n";
        return 1;
    }
    return 0;
}
