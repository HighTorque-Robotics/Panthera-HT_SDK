#include "example_com_options.hpp"
// Migrated from motor_example/01_motor_get_status.py.
#include "MotorSupport.hpp"
using namespace motor_example;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(
        argc, argv,
        [](Context &c) {
            while (true) {
                c.check();
                c.show();
                c.wait(.5);
            }
        },
        true);
}
