#include "example_com_options.hpp"
// Migrated from motor_example/09_set_zero.py.
#include "MotorSupport.hpp"
using namespace motor_example;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        while (c.now() < 5) {
            c.show();
            c.wait(.5);
        }
        if (c.robot)
            c.robot->set_reset_zero();
        c.wait(1);
        if (c.robot)
            c.robot->set_reset();
        c.wait(1);
        while (true) {
            c.show();
            c.wait(.5);
        }
    });
}
