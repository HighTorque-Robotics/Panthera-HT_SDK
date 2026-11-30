#include "example_com_options.hpp"
// Migrated from motor_example/03_velocity_control.py.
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
                    c.robot->Motors[i]->velocity(std::fmod(t, 6) < 3 ? -.2 : .2);
            c.send();
            c.wait(.001);
        }
    });
}
