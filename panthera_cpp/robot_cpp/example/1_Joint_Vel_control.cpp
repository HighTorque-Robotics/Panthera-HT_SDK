#include "example_com_options.hpp"
// Python parity: 1_Joint_Vel_control.py
#include "MigrationSupport.hpp"
using namespace migration;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        while (true) {
            c.check();
            Vec v(6, 0);
            v[0] = std::fmod(c.now(), 6) < 3 ? -.2 : .2;
            if (!c.simulate && !c.robot->jointVel(v))
                throw std::runtime_error("Velocity rejected");
            std::cout << "Target velocity " << v[0] << " position " << c.q()[0] << '\n';
            c.wait(.1);
        }
    });
}
