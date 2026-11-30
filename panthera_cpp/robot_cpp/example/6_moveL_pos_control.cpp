#include "example_com_options.hpp"
#include "MigrationSupport.hpp"
using namespace migration;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        std::cout << "moveL 位置控制：回到关节零位\n";
        c.move(Vec(6, 0));
        Eigen::Matrix3d r;
        r << 0, 0, 1, 0, 1, 0, -1, 0, 0;
        std::cout << "求解初始工作位姿 IK：[0.240, 0, 0.100] m\n";
        auto q = c.robot->inverseKinematics({.24, 0, .1}, &r, c.q());
        if (q.empty())
            throw std::runtime_error("Initial IK failed");
        c.move(q);
        for (auto step :
             std::vector<std::array<double, 4>>{{.1, 0, 0, 2}, {0, .08, 0, 1.5}, {-.04, -.04, .04, 2}}) {
            auto start = c.pose(), end = start;
            end.position += Eigen::Vector3d(step[0], step[1], step[2]);
            c.path({start, end}, step[3]);
            c.wait(.5);
        }
        auto origin = c.pose();
        std::vector<Robot::CartesianPose> square;
        for (auto offset : std::vector<Eigen::Vector3d>{
                 {0, 0, 0}, {-.07, 0, 0}, {-.07, -.07, 0}, {0, -.07, 0}, {0, 0, 0}}) {
            auto p = origin;
            p.position += offset;
            square.push_back(p);
        }
        std::cout << "正方形路径：边长 0.070 m\n";
        c.path(square, 3);
        std::cout << "moveL 位置控制：回到关节零位\n";
        c.move(Vec(6, 0));
    });
}
