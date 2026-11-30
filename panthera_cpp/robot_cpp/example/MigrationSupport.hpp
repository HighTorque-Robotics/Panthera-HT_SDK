#include "example_com_options.hpp"
#pragma once
#include "ExampleConfig.hpp"
#include "panthera/Panthera.hpp"
#include <chrono>
#include <csignal>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <thread>
#include <windows.h>
namespace migration {
using Robot = panthera::Panthera;
using Vec = std::vector<double>;
inline std::string values(const Vec &v) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3) << '[';
    for(size_t i=0;i<v.size();++i) { if(i) out << ", "; out << v[i]; }
    return out.str()+']';
}
inline void describePose(const Robot::CartesianPose &pose) {
    auto euler=Robot::rotationMatrixToEuler(pose.rotation);
    std::cout << "  末端位置 (m): " << values({pose.position.x(),pose.position.y(),pose.position.z()})
              << "，姿态 RPY (deg): " << values({euler[0],euler[1],euler[2]}) << '\n';
}
inline volatile std::sig_atomic_t interrupted = 0;
inline void signal(int) {
    interrupted = 1;
}
struct Cancelled : std::exception {};
struct Context {
    std::string config, output = "tracking.svg";
    bool simulate = false, execute = false;
    double seconds = std::numeric_limits<double>::infinity(), virtualTime = 0;
    std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    std::unique_ptr<Robot> robot;
    Vec simulatedQ = Vec(6, 0);
    int moveStep=0, pathStep=0;
    Context(int argc, char **argv) {
        for (int i = 1; i < argc; i++) {
            std::string a = argv[i];
            if (a == "--simulate")
                simulate = true;
            else if (a == "--execute")
                execute = true;
            else if ((a == "--config" || a == "--seconds" || a == "--output") && i + 1 < argc) {
                std::string v = argv[++i];
                if (a == "--config")
                    config = v;
                else if (a == "--output")
                    output = v;
                else {
                    seconds = std::stod(v);
                    if (!std::isfinite(seconds) || seconds <= 0)
                        throw std::invalid_argument("Invalid seconds");
                }
            } else
                throw std::invalid_argument(
                    "Usage: --config YAML [--execute | --simulate] [--seconds N] [--output tracking.svg]");
        }
        if (config.empty())
            config=pantheraExampleConfig();
        if (!simulate && !execute && !pantheraInteractiveApproved())
            throw std::invalid_argument("Add --execute for hardware control");
        if (simulate && !std::isfinite(seconds))
            seconds = 1;
        std::signal(SIGINT, signal);
        config = panthera_example::config(config);
        std::cout << "配置: " << config << "\n模式: " << (simulate ? "离线模拟" : "实机控制") << "，Ctrl+C 退出\n";
        robot = std::make_unique<Robot>(config, simulate ? Robot::ConnectionMode::ModelOnly
                                                         : Robot::ConnectionMode::Hardware);
    }
    ~Context() {
        if (robot && !simulate)
            try {
                robot->set_stop();
            } catch (...) {
            }
    }
    double now() const {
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
            auto end = now() + t;
            while (now() < end) {
                check();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        check();
    }
    Vec q() {
        if (simulate)
            return simulatedQ;
        robot->send_get_motor_state_cmd();
        for (auto s : robot->getCurrentState())
            if (s->fault)
                throw std::runtime_error("Motor fault");
        return robot->getCurrentPos();
    }
    void move(const Vec &goal, double duration = 3, bool sync = true) {
        check();
        std::cout << "\n关节运动 " << ++moveStep << "，目标 (rad): " << values(goal) << '\n';
        if(sync) std::cout << "  请求时长: " << duration << " s\n";
        else std::cout << "  目标速度: 0.500 rad/s\n";
        if (simulate)
            simulatedQ = goal;
        else if (!(sync ? robot->moveJ(goal, duration)
                        : robot->posVelMaxTorque(goal, Vec(6, .5), {21, 36, 36, 21, 10, 10})))
            throw std::runtime_error("Move rejected");
        double begin = now(), nextReport=begin+1;
        while (true) {
            auto current = q();
            double error = 0;
            for (int i = 0; i < 6; i++)
                error = std::max(error, std::abs(current[i] - goal[i]));
            // Match Python Joint_Pos_Vel/moveJ's default arrival tolerance.
            constexpr double arrivalTolerance = .1;
            if (error <= arrivalTolerance)
                break;
            if (now() - begin > duration + 15) {
                std::cerr << "Arrival tolerance: " << arrivalTolerance << " rad; joint errors (rad):";
                for (size_t i = 0; i < goal.size(); ++i)
                    std::cerr << " J" << i + 1 << '=' << std::abs(current[i] - goal[i]);
                std::cerr << '\n';
                throw std::runtime_error("Move timeout");
            }
            if(now()>=nextReport) {
                std::cout << "  等待到位，最大误差: " << error << " rad，已等待 " << now()-begin << " s\n";
                nextReport=now()+1;
            }
            wait(.01);
        }
        std::cout << (simulate ? "  模拟目标已更新（未验证实机到位）\n" : "  反馈到位：所有关节误差 <= 0.1 rad\n");
        wait(.1);
    }
    void mit(const Vec &pos, const Vec &vel, const Vec &gravity) {
        if (simulate)
            simulatedQ = pos;
        else if (!robot->posVelTorqueKpKd(pos, vel, gravity, {30, 50, 60, 25, 15, 10},
                                          {3, 5, 6, 2.5, 1.5, 1}))
            throw std::runtime_error("MIT rejected");
    }
    Robot::CartesianPose pose() {
        auto f = robot->forwardKinematics(q());
        return {f.transform.block<3, 1>(0, 3), f.transform.block<3, 3>(0, 0)};
    }
    void path(const std::vector<Robot::CartesianPose> &poses, double duration) {
        std::cout << "\n笛卡尔路径 " << ++pathStep << "，位姿数: " << poses.size() << "，请求时长: " << duration << " s\n";
        for(const auto &pose:poses) describePose(pose);
        auto p = robot->computeCartesianPath(poses, false, q());
        std::cout << "  规划完成比例: " << p.fraction*100 << "% ，关节路径点: " << p.positions.size() << '\n';
        if (p.fraction != 1)
            throw std::runtime_error("Incomplete path: no commands sent");
        std::vector<double> times;
        try {
            times = robot->computeTimeParameterization(p.positions, duration);
        } catch (const std::invalid_argument &e) {
            if (std::string(e.what()).find("duration") == std::string::npos)
                throw;
            std::cout << "Using limit-based duration\n";
            times = robot->computeTimeParameterization(p.positions, 0);
        }
        auto t = robot->smoothTrajectorySpline(p.positions, times);
        robot->validateTrajectory(t);
        std::cout << "  样条采样点: " << t.timestamps.size() << "，实际规划时长: " << t.timestamps.back() << " s，开始执行\n";
        double begin = now(), nextReport=begin;
        for (size_t i = 0; i < t.timestamps.size(); i++) {
            check();
            double delay = begin + t.timestamps[i] - now();
            if (delay > 0)
                wait(delay);
            auto g = robot->getGravity(q());
            mit(t.positions[i], t.velocities[i], g);
            if(now()>=nextReport) {
                std::cout << "  轨迹进度: " << 100*(i+1)/t.timestamps.size() << "%\n";
                nextReport=now()+1;
            }
        }
        std::cout << "  轨迹指令发送完成（不代表反馈已到位）\n";
    }
    bool key(int code) {
        return !simulate && GetForegroundWindow() == GetConsoleWindow() && (GetAsyncKeyState(code) & 0x8000);
    }
    Vec input() {
        Vec r(6);
        std::string p = "WAQ135", n = "SDE246";
        for (int i = 0; i < 6; i++)
            r[i] = double(key(p[i])) - double(key(n[i]));
        return r;
    }
};
template <class F> int run(int argc, char **argv, F action) {
    try {
        Context c(argc, argv);
        action(c);
        std::cout << "示例流程完成\n";
        return 0;
    } catch (const Cancelled &) {
        std::cout << "Stopped\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "示例失败: " << e.what() << '\n';
        return 1;
    }
}
inline Eigen::Matrix3d rotation(int axis, double a) {
    return Eigen::AngleAxisd(a, Eigen::Vector3d::Unit(axis)).toRotationMatrix();
}
} // namespace migration
