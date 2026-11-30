#pragma once
// Shared by examples only. SDK constructors and saved YAML files are unchanged.
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <regex>
#include <set>
#include <random>
#include <vector>
#include <string>
#include <stdexcept>
#include <cstdlib>

namespace panthera_example {
inline std::vector<std::string> comPorts, leaderPorts;
inline std::vector<std::string> parsePorts(const std::string& value) {
    std::vector<std::string> result;
    std::set<std::string> seen;
    size_t start = 0;
    do {
        const auto end = value.find(',', start);
        auto port = value.substr(start, end == std::string::npos ? end : end - start);
        if (std::regex_match(port, std::regex("[1-9][0-9]*"))) port = "COM" + port;
        for (auto& c : port) if (c >= 'a' && c <= 'z') c -= 'a' - 'A';
        if (!std::regex_match(port, std::regex("COM[1-9][0-9]*")) || !seen.insert(port).second)
            throw std::invalid_argument("Invalid/duplicate COM port: " + port + "; use --com COM5 or --com COM5,COM6");
        result.push_back(port);
        if (end == std::string::npos) break;
        start = end + 1;
    } while (true);
    return result;
}

// Remove only our options, leaving legacy positional arguments intact.
inline bool arguments(int& argc, char** argv, bool dualArm = false) {
    try {
        bool check = false;
        int remaining = 1;
        comPorts.clear(); leaderPorts.clear();
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--com" || arg == "--leader-com") {
                if (arg == "--leader-com" && !dualArm)
                    throw std::invalid_argument("--leader-com is only supported by 5_teleop_control");
                auto& ports = arg == "--com" ? comPorts : leaderPorts;
                if (!ports.empty()) throw std::invalid_argument("Repeated option: " + arg);
                if (++i >= argc) throw std::invalid_argument("Missing value for " + arg);
                ports = parsePorts(argv[i]);
            } else if (arg == "--check-com") {
                check = true;
            } else if (arg == "--help-com") {
                std::cout << "--com COM5 (or 5, or COM5,COM6): override ports for this run only\n"
                          << "--leader-com COM6: leader override, teleop only; --com selects follower\n"
                          << "--check-com: validate/print arguments without opening hardware\n";
                std::exit(0);
            } else {
                argv[remaining++] = argv[i];
            }
        }
        argc = remaining; argv[argc] = nullptr;
        for (const auto& p : leaderPorts)
            for (const auto& other : comPorts)
                if (p == other) throw std::invalid_argument("Leader and follower cannot use the same COM port");
        if (check) {
            std::cout << "COM:";
            for (const auto& p : comPorts) std::cout << ' ' << p;
            std::cout << "\nLeader COM:";
            for (const auto& p : leaderPorts) std::cout << ' ' << p;
            std::cout << "\nPASS: arguments only; no hardware opened\n";
            std::exit(0);
        }
        return true;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return false;
    }
}

struct TemporaryConfigs {
    std::filesystem::path directory;
    size_t sequence = 0;
    ~TemporaryConfigs() {
        if (!directory.empty()) {
            std::error_code error;
            std::filesystem::remove_all(directory, error);
        }
    }
    std::filesystem::path next() {
        if (directory.empty()) {
            std::random_device random;
            for (int i = 0; i < 100; ++i) {
                auto candidate = std::filesystem::temp_directory_path() /
                    ("panthera-com-" + std::to_string(random()) + "-" + std::to_string(random()));
                if (std::filesystem::create_directory(candidate)) { directory = candidate; break; }
            }
            if (directory.empty()) throw std::runtime_error("Cannot create temporary COM configuration directory");
        }
        return directory / (std::to_string(++sequence) + ".yaml");
    }
};
inline TemporaryConfigs& temporaryConfigs() { static TemporaryConfigs files; return files; }
inline void save(const std::filesystem::path& path, const YAML::Node& node) {
    std::ofstream out(path);
    out << node;
    out.close();
    if (!out) throw std::runtime_error("Cannot write temporary COM configuration");
}
inline void writeConfig(const std::string& source, const std::vector<std::string>& ports,
                        const std::filesystem::path& output, const std::filesystem::path& motorOutput) {
    const auto original = std::filesystem::absolute(std::filesystem::u8path(source));
    auto root = YAML::LoadFile(original.u8string());
    auto motorPath = original;
    if (root["robot"]["param_file"])
        motorPath = original.parent_path() / std::filesystem::u8path(root["robot"]["param_file"].as<std::string>());
    auto motor = YAML::LoadFile(motorPath.u8string());
    motor["robot"]["Serial_Ports"] = ports;
    if (root["robot"]["param_file"]) {
        save(motorOutput, motor);
        root["robot"]["param_file"] = motorOutput.u8string();
        if (root["urdf"] && root["urdf"]["file_path"]) {
            const auto model = original.parent_path() / std::filesystem::u8path(root["urdf"]["file_path"].as<std::string>());
            root["urdf"]["file_path"] = model.lexically_normal().u8string();
        }
        save(output, root);
    } else save(output, motor);
}
inline std::string config(const std::string& source, bool leader = false) {
    const auto& ports = leader ? leaderPorts : comPorts;
    if (ports.empty()) return source;
    const auto output = temporaryConfigs().next();
    const auto motorOutput = temporaryConfigs().next();
    writeConfig(source, ports, output, motorOutput);
    std::cout << (leader ? "Leader" : "Robot") << " COM override:";
    for (const auto& p : ports) std::cout << ' ' << p;
    std::cout << '\n';
    return output.u8string();
}
} // namespace panthera_example
