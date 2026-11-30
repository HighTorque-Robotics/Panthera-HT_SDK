#include "example_com_options.hpp"
// Native C++ HTTP host. All recording/planning/control uses TrajectoryStudio, never Python.
#define WIN32_LEAN_AND_MEAN
#include "panthera/TrajectoryStudio.hpp"
#include "panthera/third_party/json.hpp"
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <sstream>
#include <windows.h>
#include <winsock2.h>
#include <ws2tcpip.h>
#include "ExampleConfig.hpp"
#include <shellapi.h>
namespace {
volatile std::sig_atomic_t stop = 0;
void signal(int) {
    stop = 1;
}
struct Socket {
    SOCKET s = INVALID_SOCKET;
    ~Socket() {
        if (s != INVALID_SOCKET)
            closesocket(s);
    }
};
} // namespace
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    WSADATA wsa;
    bool initialized = false;
    try {
        std::string config, dir = "trajectory";
        bool simulate = false, execute = pantheraInteractiveApproved();
        double seconds = 0;
        for (int i = 1; i < argc; i++) {
            std::string a = argv[i];
            if (a == "--simulate")
                simulate = true;
            else if (a == "--execute")
                execute = true;
            else if ((a == "--config" || a == "--dir" || a == "--seconds") && i + 1 < argc) {
                std::string v = argv[++i];
                if (a == "--config")
                    config = v;
                else if (a == "--dir")
                    dir = v;
                else {
                    seconds = std::stod(v);
                    if (!std::isfinite(seconds) || seconds <= 0)
                        throw std::invalid_argument("Invalid seconds");
                }
            } else
                throw std::invalid_argument(
                    "Usage: --config YAML [--dir trajectory] [--simulate | --execute] [--seconds N]");
        }
        if (config.empty())
            config=pantheraExampleConfig();
        wchar_t module[32768];
        GetModuleFileNameW(nullptr, module, 32768);
        auto htmlPath = std::filesystem::path(module).parent_path() / "trajectory_studio.html";
        std::ifstream input(htmlPath);
        if (!input)
            throw std::runtime_error("Missing trajectory_studio.html beside executable");
        std::string html((std::istreambuf_iterator<char>(input)), {});
        config = panthera_example::config(config);
        panthera::TrajectoryStudio studio(config, dir, simulate, execute);
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
            throw std::runtime_error("WSAStartup failed");
        initialized = true;
        Socket listener;
        listener.s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (listener.s == INVALID_SOCKET)
            throw std::runtime_error("socket failed");
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = 0;
        if (bind(listener.s, (sockaddr *)&address, sizeof(address)) || listen(listener.s, 8))
            throw std::runtime_error("bind/listen failed");
        int length = sizeof(address);
        getsockname(listener.s, (sockaddr *)&address, &length);
        std::random_device random;
        std::ostringstream token;
        for (int i = 0; i < 8; i++)
            token << std::hex << random();
        std::string secret = token.str();
        std::cout << (simulate ? "SIMULATION" : "HARDWARE")
                  << " GUI: http://127.0.0.1:" << ntohs(address.sin_port) << "/?token=" << secret
                  << std::endl;
        if(argc==1){std::string url="http://127.0.0.1:"+std::to_string(ntohs(address.sin_port))+"/?token="+secret;ShellExecuteA(nullptr,"open",url.c_str(),nullptr,nullptr,SW_SHOWNORMAL);}
        std::signal(SIGINT, signal);
        auto start = std::chrono::steady_clock::now();
        while (!stop &&
               (seconds == 0 ||
                std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() < seconds)) {
            fd_set fds;
            FD_ZERO(&fds);
            FD_SET(listener.s, &fds);
            timeval timeout{0, 100000};
            if (select(0, &fds, nullptr, nullptr, &timeout) <= 0)
                continue;
            Socket client;
            client.s = accept(listener.s, nullptr, nullptr);
            if (client.s == INVALID_SOCKET)
                continue;
            DWORD ms = 1500;
            setsockopt(client.s, SOL_SOCKET, SO_RCVTIMEO, (char *)&ms, sizeof(ms));
            setsockopt(client.s, SOL_SOCKET, SO_SNDTIMEO, (char *)&ms, sizeof(ms));
            std::string response, type = "application/json; charset=utf-8", status = "200 OK";
            try {
                std::string request;
                char buffer[8192];
                size_t end;
                while ((end = request.find("\r\n\r\n")) == std::string::npos) {
                    int n = recv(client.s, buffer, sizeof(buffer), 0);
                    if (n <= 0)
                        throw std::runtime_error("Incomplete request");
                    request.append(buffer, n);
                    if (request.size() > 32768)
                        throw std::runtime_error("Headers too large");
                }
                std::istringstream header(request.substr(0, end));
                std::string method, path, version, line;
                header >> method >> path >> version;
                std::getline(header, line);
                size_t size = 0;
                std::string supplied;
                while (std::getline(header, line)) {
                    auto colon = line.find(':');
                    if (colon == std::string::npos)
                        continue;
                    std::string key = line.substr(0, colon), value = line.substr(colon + 1);
                    std::transform(key.begin(), key.end(), key.begin(),
                                   [](unsigned char c) { return char(std::tolower(c)); });
                    value.erase(0, value.find_first_not_of(" \t"));
                    if (!value.empty() && value.back() == '\r')
                        value.pop_back();
                    if (key == "content-length")
                        size = std::stoul(value);
                    if (key == "x-panthera-token")
                        supplied = value;
                }
                if (method == "GET" && path == "/?token=" + secret) {
                    response = html;
                    type = "text/html; charset=utf-8";
                } else if (method == "POST" && path == "/api" && supplied == secret) {
                    if (size > 1024 * 1024)
                        throw std::runtime_error("Request too large");
                    std::string body = request.substr(end + 4);
                    while (body.size() < size) {
                        int n = recv(client.s, buffer, sizeof(buffer), 0);
                        if (n <= 0)
                            throw std::runtime_error("Incomplete body");
                        body.append(buffer, n);
                    }
                    response = studio.request(body.substr(0, size));
                } else {
                    status = "403 Forbidden";
                    response = "{\"error\":\"Use the URL printed by the launcher\"}";
                }
            } catch (const std::exception &e) {
                status = "400 Bad Request";
                response = nlohmann::json{{"error", e.what()}}.dump();
            }
            std::string message = "HTTP/1.1 " + status + "\r\nContent-Type: " + type +
                                  "\r\nContent-Length: " + std::to_string(response.size()) +
                                  "\r\nConnection: close\r\nCache-Control: "
                                  "no-store\r\nX-Content-Type-Options: nosniff\r\n\r\n" +
                                  response;
            size_t sent = 0;
            while (sent < message.size()) {
                int n = send(client.s, message.data() + sent,
                             int(std::min<size_t>(65536, message.size() - sent)), 0);
                if (n <= 0)
                    break;
                sent += n;
            }
        }
        studio.request("{\"command\":\"stop\"}");
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        if (initialized)
            WSACleanup();
        return 1;
    }
}
