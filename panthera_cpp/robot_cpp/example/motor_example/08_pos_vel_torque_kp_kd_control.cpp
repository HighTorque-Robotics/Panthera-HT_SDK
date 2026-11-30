#include "example_com_options.hpp"
// Migrated from motor_example/08_pos_vel_torque_kp_kd_control.py.
#include "MotorSupport.hpp"
using namespace motor_example;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        while (true) {
            c.check();
            double t = c.now();
            for (size_t i = 0; i < c.count(); i++)
                if (c.robot)
                    c.robot->Motors[i]->pos_vel_tqe_kp_kd(M_PI * std::sin(2 * M_PI * .1 * t),
                                                          .2 * M_PI * M_PI * std::cos(2 * M_PI * .1 * t), 0,
                                                          2, .5);
            c.send();
            c.wait(.001);
        }
    });
}
