#include "example_com_options.hpp"
#pragma once
#include "../ExampleConfig.hpp"
#include "hardware/robot.hpp"
#include <chrono>
#include <cmath>
#include <csignal>
#include <filesystem>
#include <limits>
#include <regex>
#include <yaml-cpp/yaml.h>
namespace motor_example {
inline volatile std::sig_atomic_t interrupted = 0;
inline void signal(int) {
    interrupted = 1;
}
struct Cancelled : std::exception {};
struct Context {
    std::unique_ptr<hightorque_robot::robot> robot;
    bool simulate = false;
    double seconds = std::numeric_limits<double>::infinity(), virtualTime = 0;
    std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    Context(int argc, char **argv, bool readOnly = false) {
        std::string config;
        bool execute = false;
        for (int i = 1; i < argc; i++) {
            std::string a = argv[i];
            if (a == "--simulate")
                simulate = true;
            else if (a == "--execute")
                execute = true;
            else if ((a == "--seconds" || a == "--config") && i + 1 < argc) {
                std::string v = argv[++i];
                if (a == "--config")
                    config = v;
                else {
                    seconds = std::stod(v);
                    if (!std::isfinite(seconds) || seconds <= 0)
                        throw std::invalid_argument("Invalid seconds");
                }
            } else
                throw std::invalid_argument("Unknown/missing argument");
        }
        if (simulate) {
            if (!std::isfinite(seconds))
                seconds = 1;
        } else {
            if (!execute && !readOnly && !pantheraInteractiveApproved())
                throw std::invalid_argument("Add --execute");
            if (config.empty())
                config=(std::filesystem::u8path(pantheraExampleConfig()).parent_path()/"single_motor.yaml").u8string();
            config = std::filesystem::absolute(std::filesystem::u8path(config)).u8string();
            config = panthera_example::config(config);
            auto cfg = YAML::LoadFile(config);
            auto path = std::filesystem::u8path(config);
            if (cfg["robot"]["param_file"])
                path = path.parent_path() / cfg["robot"]["param_file"].as<std::string>();
            auto m = YAML::LoadFile(path.u8string());
            auto ports = m["robot"]["Serial_Ports"];
            if (!ports || ports.size() == 0)
                throw std::invalid_argument("Configure explicit Serial_Ports");
            for (auto p : ports)
                if (!std::regex_match(p.as<std::string>(), std::regex("COM[1-9][0-9]*", std::regex::icase)))
                    throw std::invalid_argument("Invalid COM port");
            robot = std::make_unique<hightorque_robot::robot>(config);
        }
        std::signal(SIGINT, signal);
    }
    ~Context() {
        if (robot)
            try {
                robot->set_stop();
            } catch (...) {
            }
    }
    size_t count() {
        return simulate ? 2 : robot->Motors.size();
    }
    double now() {
        return simulate ? virtualTime
                        : std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    }
    void check() {
        if (interrupted || now() >= seconds)
            throw Cancelled();
    }
    void wait(double t) {
        check();
        if (simulate)
            virtualTime += std::max(.001, t);
        else {
            double end = now() + t;
            while (now() < end) {
                check();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        check();
    }
    void send() {
        if (robot)
            robot->motor_send_cmd();
    }
    void show() {
        if (robot)
            robot->send_get_motor_state_cmd();
        for (size_t i = 0; i < count(); i++) {
            std::cout << "Motor " << i + 1;
            if (robot) {
                auto s = robot->Motors[i]->get_current_motor_state();
                std::cout << " pos=" << s->position << " vel=" << s->velocity << " torque=" << s->torque
                          << " mode=" << int(s->mode) << " fault=" << int(s->fault);
            } else
                std::cout << " SIMULATED";
            std::cout << '\n';
        }
    }
};
template <class F> int run(int argc, char **argv, F action, bool readOnly = false) {
    try {
        Context c(argc, argv, readOnly);
        action(c);
        return 0;
    } catch (const Cancelled &) {
        std::cout << "Stopped\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
} // namespace motor_example
