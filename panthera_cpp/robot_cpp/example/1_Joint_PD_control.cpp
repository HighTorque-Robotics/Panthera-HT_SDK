#include "example_com_options.hpp"
// Python parity: 1_Joint_PD_control.py
#include "MigrationSupport.hpp"
using namespace migration;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        Vec q = {0, .7, .9, -.1, 0, 0}, kp = {4, 10, 10, 2, 2, 1}, kd = {.5, .8, .8, .2, .2, .1};
        while (true) {
            c.check();
            if (!c.simulate) {
                if (!c.robot->posVelTorqueKpKd(q, Vec(6, 0), Vec(6, 0), kp, kd))
                    throw std::runtime_error("PD rejected");
                c.robot->gripperOpen();
            } else
                c.simulatedQ = q;
            for (auto p : c.q())
                std::cout << p << ' ';
            std::cout << '\n';
            c.wait(1);
        }
    });
}
