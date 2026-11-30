#include "example_com_options.hpp"
// Migrated from motor_example/07_pos_vel_maxtorque_control.py.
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
                    c.robot->Motors[i]->pos_vel_MAXtqe(std::fmod(t, 6) < 3 ? 1 : 0, .5, 3);
            c.send();
            c.wait(.001);
        }
    });
}
