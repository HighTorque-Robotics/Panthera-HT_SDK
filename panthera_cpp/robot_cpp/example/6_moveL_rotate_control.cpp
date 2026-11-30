#include "example_com_options.hpp"
#include "MigrationSupport.hpp"
using namespace migration;
namespace {
struct RotationPlan {
    Vec initial;
    std::vector<Robot::TimedTrajectory> trajectories;
};
// Pure model calculation: finish every segment before opening hardware.
RotationPlan preflight(const std::string &config) {
    std::cout << "moveL 姿态控制：完整路径预检，工作位置 [0.320, 0, 0.250] m，圆锥倾角 15 deg\n";
    Robot model(config, Robot::ConnectionMode::ModelOnly);
    RotationPlan plan;
    const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
    Vec seed(6, 0);
    plan.initial = model.inverseKinematics({.32, 0, .25}, &identity, seed);
    if (plan.initial.empty())
        throw std::runtime_error("Preflight: initial IK failed; no hardware opened");
    seed = plan.initial;
    auto fk = model.forwardKinematics(seed);
    Robot::CartesianPose pose{fk.transform.block<3, 1>(0, 3), fk.transform.block<3, 3>(0, 0)};
    auto add = [&](const Eigen::Matrix3d &target, double duration, const std::string &label) {
        auto end = pose;
        end.rotation = target;
        std::cout << "预检 " << label << "，请求时长 " << duration << " s\n";
        describePose(end);
        auto path = model.computeCartesianPath({pose, end}, false, seed);
        if (path.fraction != 1.0 || path.positions.empty())
            throw std::runtime_error("Preflight: " + label + " incomplete (fraction=" +
                std::to_string(path.fraction) + "); IK/joint-continuity check failed. No hardware opened; no motion sent.");
        std::vector<double> times;
        try { times = model.computeTimeParameterization(path.positions, duration); }
        catch (const std::invalid_argument &e) {
            if (std::string(e.what()).find("duration") == std::string::npos) throw;
            times = model.computeTimeParameterization(path.positions, 0);
        }
        auto trajectory = model.smoothTrajectorySpline(path.positions, times);
        model.validateTrajectory(trajectory);
        seed = path.positions.back();
        auto reached = model.forwardKinematics(seed);
        pose = {reached.transform.block<3, 1>(0, 3), reached.transform.block<3, 3>(0, 0)};
        plan.trajectories.push_back(std::move(trajectory));
        std::cout << "Preflight OK: " << label << "，采样点 " << plan.trajectories.back().timestamps.size()
                  << "，规划时长 " << plan.trajectories.back().timestamps.back() << " s" << std::endl;
    };
    add(rotation(2, M_PI / 4), 3, "Z rotation");
    add(Eigen::Matrix3d(pose.rotation * rotation(1, M_PI / 4)), 3, "local Y rotation");
    add(Eigen::Matrix3d(pose.rotation * rotation(0, -M_PI / 4)), 3, "local X rotation");
    add(identity, 3, "identity rotation");
    // 15-degree tilt with yaw cancellation avoids the original full wrist twist.
    // Every segment must still pass IK, continuity and trajectory-limit checks.
    for (int i = 0; i < 8; ++i)
        add(Eigen::Matrix3d(rotation(2, 2 * M_PI * i / 8) * rotation(1, M_PI / 12) * rotation(2, -2 * M_PI * i / 8)),
            1.5, "cone step " + std::to_string(i + 1) + "/8");
    return plan;
}
}
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    try {
        std::string config = pantheraExampleConfig();
        bool offline = false;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--config" && i + 1 < argc) config = argv[++i];
            if (arg == "--simulate") offline = true;
        }
        // A partial plan must not cause a mid-sequence exit and loss of support.
        const auto plan = preflight(config);
        if (offline) {
            std::cout << "PASS: full rotation sequence planned and validated; no hardware opened\n";
            return 0;
        }
        return run(argc, argv, [&](Context &c) {
            c.move(Vec(6, 0));
            c.move(plan.initial, 1.5);
            for (size_t i = 0; i < plan.trajectories.size(); ++i) {
                c.check();
                std::cout << "执行姿态段 " << i+1 << "/12，规划时长 " << plan.trajectories[i].timestamps.back() << " s\n";
                if (!c.robot->executeTrajectory(plan.trajectories[i], {}, [&] {
                    return interrupted || c.now() >= c.seconds;
                })) throw std::runtime_error("Rotation execution stopped");
                std::cout << "  姿态段指令发送完成（不代表反馈已到位）\n";
                c.wait(i < 4 ? 1 : .5);
            }
            c.move(Vec(6, 0));
        });
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
