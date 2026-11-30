#include "example_com_options.hpp"
// Python parity: 1_Joint_PosVel_control.py
#include "MigrationSupport.hpp"
using namespace migration;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        std::cout << "回到关节零位\n";
        c.move(Vec(6, 0), 3, false);
        c.wait(1);
        int step = 0;
        for (auto q :
             std::vector<Vec>{{0, 1.2, 1.2, .4, 0, 0}, {0, .8, .8, .3, 0, 0}, {0, 1.2, 1.2, .4, 0, 0}}) {
            c.move(q, 3, false);
            std::cout << "夹爪动作: " << (step==1 ? "打开" : "闭合") << "\n";
            if (!c.simulate) {
                if (step == 1)
                    c.robot->gripperOpen();
                else
                    c.robot->gripperClose();
            }
            step++;
            c.wait(2);
        }
        std::cout << "回到关节零位\n";
        c.move(Vec(6, 0), 3, false);
        c.wait(4);
    });
}
