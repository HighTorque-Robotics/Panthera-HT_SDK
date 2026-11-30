#include "example_com_options.hpp"
#include "MigrationSupport.hpp"
using namespace migration;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        c.move({0, .5, .6, 0, 0, 0});
        Eigen::Matrix<double, 6, 1> smooth = Eigen::Matrix<double, 6, 1>::Zero();
        std::cout << "Focus console: W/S X, A/D Y, Q/E Z, 1/2 Rx, 3/4 Ry, 5/6 Rz; Esc exit\n";
        while (!c.key(VK_ESCAPE)) {
            c.check();
            auto q = c.q();
            auto f = c.robot->forwardKinematics(q);
            auto r = f.transform.block<3, 3>(0, 0);
            double m = c.robot->getManipulability(q), scale = std::clamp(m / .01, 0., 1.),
                   d = .01 * (1 + std::max(0., .01 - m) * 100);
            auto input = c.input();
            for (int i = 0; i < 6; i++)
                smooth[i] += .02 * (input[i] * (i < 3 ? .3 : 2) * scale - smooth[i]);
            Eigen::Matrix<double, 6, 1> world;
            world.head<3>() = r * smooth.head<3>();
            world.tail<3>() = r * smooth.tail<3>();
            Eigen::VectorXd v = Robot::computeDampedPseudoinverse(c.robot->getJacobian(q), d) * world;
            Vec velocity(6);
            for (int i = 0; i < 6; i++)
                velocity[i] = std::clamp(v[i], i < 4 ? -2. : -3., i < 4 ? 2. : 3.);
            if (!c.simulate && !c.robot->jointVel(velocity))
                throw std::runtime_error("Velocity rejected");
            c.wait(.01);
        }
    });
}
