#include "example_com_options.hpp"
#include "MigrationSupport.hpp"
using namespace migration;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    return run(argc, argv, [](Context &c) {
        c.move({0, .5, .6, 0, 0, 0});
        auto q = c.q();
        auto target = c.pose();
        std::cout << "Focus console: W/S X, A/D Y, Q/E Z, 1/2 Rx, 3/4 Ry, 5/6 Rz; Esc exit\n";
        while (!c.key(VK_ESCAPE)) {
            c.check();
            auto input = c.input();
            auto next = target;
            bool changed = false;
            for (int i = 0; i < 3; i++) {
                next.position[i] += .005 * input[i];
                next.rotation = next.rotation * rotation(i, .03 * input[i + 3]);
                changed |= input[i] != 0 || input[i + 3] != 0;
            }
            if (changed) {
                auto result = c.robot->inverseKinematics(next.position, &next.rotation, q, 1000, 1e-4, .01,
                                                         true, false);
                bool valid = result.size() == 6;
                for (size_t i = 0; valid && i < 6; i++)
                    valid = std::abs(result[i] - q[i]) <= .2;
                if (valid) {
                    q = result;
                    target = next;
                } else
                    std::cout << "IK failed/jump rejected; holding last target\n";
            }
            c.mit(q, Vec(6, 0), c.robot->getGravity(c.q()));
            c.wait(.01);
        }
    });
}
