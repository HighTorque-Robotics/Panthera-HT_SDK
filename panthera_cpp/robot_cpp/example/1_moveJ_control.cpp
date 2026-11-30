#include "example_com_options.hpp"
// Python parity: 1_moveJ_control.py
#include "MigrationSupport.hpp"
using namespace migration;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        c.q();
        c.wait(.5);
        c.q();
        c.wait(.5);
        std::cout << "回到关节零位\n";
        c.move(Vec(6, 0), 2);
        c.wait(1);
        int step = 0;
        for (auto q :
             std::vector<Vec>{{.5, .8, .8, .3, 0, 0}, {-.3, 1.2, 1.2, .4, 0, 0}, {.5, .8, .8, .3, 0, 0}}) {
            c.move(q, step == 1 ? 1.5 : 3);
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
        c.move(Vec(6, 0), 1);
        c.wait(4);
    });
}
