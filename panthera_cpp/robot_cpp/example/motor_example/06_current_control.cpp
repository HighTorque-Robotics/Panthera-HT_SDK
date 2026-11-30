#include "example_com_options.hpp"
// Migrated from motor_example/06_current_control.py.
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
                    c.robot->Motors[i]->current(.4 * std::sin(2 * M_PI * .1 * t));
            c.send();
            c.wait(.001);
        }
    });
}
