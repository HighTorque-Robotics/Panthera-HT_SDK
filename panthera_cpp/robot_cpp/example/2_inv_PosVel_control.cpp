#include "example_com_options.hpp"
#include "MigrationSupport.hpp"
using namespace migration;
namespace {
std::vector<Vec> preflight(const std::string &config) {
    Robot model(config, Robot::ConnectionMode::ModelOnly);
    const Eigen::Matrix3d orientation = rotation(1, M_PI / 2);
    const std::vector<Eigen::Vector3d> targets = {{.20, 0, .10}, {.20, 0, .15}};
    Vec seed(6, 0);
    std::vector<Vec> result;
    for (size_t i = 0; i < targets.size(); ++i) {
        std::cout << "预检目标 " << i + 1 << "，固定姿态 Ry(90 deg)\n";
        describePose({targets[i], orientation});
        auto q = model.inverseKinematics(targets[i], &orientation, seed, 1000, 1e-4,
                                         .01, true, false);
        if (q.empty()) throw std::runtime_error("Target IK failed; no hardware opened; no motion sent");
        std::cout << "  关节目标 (rad): " << values(q) << '\n';
        result.push_back(q);
        seed = q;
    }
    return result;
}
}
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    try {
        std::string config = pantheraExampleConfig();
        bool offline = false;
        for (int i = 1; i < argc; ++i) {
            std::string arg = argv[i];
            if (arg == "--config" && i + 1 < argc) config = argv[++i];
            else if (arg == "--simulate") offline = true;
        }
        const auto targets = preflight(config);
        if (offline) {
            std::cout << "PASS: 两个目标逆解预检通过，未连接硬件\n";
            return 0;
        }
        return run(argc, argv, [&](Context &c) {
            // Context::move uses the configured torque limits, checks command rejection,
            // motor faults and arrival, and reports joint errors on timeout.
            std::cout << "初始归零\n";
            c.move(Vec(6, 0), 3);
            for (size_t i = 0; i < targets.size(); ++i) {
                std::cout << "执行目标 " << i + 1 << '\n';
                c.move(targets[i], 3);
                std::cout << "保持位置 3 s\n";
                c.wait(3);
            }
            std::cout << "返回零位\n";
            c.move(Vec(6, 0), 3);
            std::cout << "保持零位 2 s；程序退出后电机停止，请支撑机械臂\n";
            c.wait(2);
        });
    } catch (const std::exception &e) {
        std::cerr << "示例失败: " << e.what() << '\n';
        return 1;
    }
}
