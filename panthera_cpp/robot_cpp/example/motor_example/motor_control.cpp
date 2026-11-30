#include "example_com_options.hpp"
#include "MotorSupport.hpp"
using namespace motor_example;
int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    int choice = 0;
    bool simulated = false;
    for (int i = 1; i < argc; i++)
        simulated |= std::string(argv[i]) == "--simulate";
    std::cout << "1 Basic; 2 Multi-motor; 3 Sine; 4 Advanced; 5 Information; 6 Timeout; 0 All\n";
    if (!simulated)
        std::cin >> choice;
    if (choice < 0 || choice > 6)
        return 1;
    return run(
        argc, argv,
        [&](Context &c) {
            for (int n = 1; n <= 6; n++) {
                if (choice != 0 && choice != n)
                    continue;
                c.check();
                switch (n) {
                case 1:
                    for (double p : {.5, -.5, 0.}) {
                        if (c.robot)
                            c.robot->Motors[0]->position(p);
                        c.send();
                        c.wait(1);
                        c.show();
                    }
                    break;
                case 2:
                    if (c.count() < 2) {
                        std::cout << "Requires 2 motors\n";
                        break;
                    }
                    for (size_t i = 0; i < c.count(); i++)
                        if (c.robot)
                            c.robot->Motors[i]->position(i % 2 == 0 ? .5 : -.5);
                    c.send();
                    c.wait(2);
                    c.show();
                    break;
                case 3: {
                    double begin = c.now();
                    while (c.now() - begin < 5) {
                        if (c.robot)
                            c.robot->Motors[0]->position(std::sin(M_PI * (c.now() - begin)));
                        c.send();
                        c.wait(.001);
                    }
                    break;
                }
                case 4:
                    for (double p : {1., -1., 0.}) {
                        if (c.robot)
                            c.robot->Motors[0]->pos_vel_MAXtqe(p, p == 0 ? .2 : .5, p == 0 ? 5 : 10);
                        c.send();
                        c.wait(2);
                    }
                    if (c.robot)
                        c.robot->Motors[0]->pos_vel_tqe_kp_kd(.5, .1, 0, 50, 5);
                    c.send();
                    c.wait(2);
                    break;
                case 5:
                    if (c.robot) {
                        auto &r = *c.robot;
                        std::cout << r.robot_params.robot_name << " motors=" << c.count()
                                  << " CANboards=" << r.robot_params.CANboard_num
                                  << " timeout=" << r.motor_timeout_ms << '\n';
                        for (auto m : r.Motors) {
                            std::cout << m->get_motor_name() << " type=" << m->get_motor_type() << ' ';
                            m->print_version();
                        }
                    }
                    c.show();
                    break;
                case 6:
                    if (c.robot) {
                        c.robot->set_timeout(int16_t(100));
                        c.robot->Motors[0]->position(1);
                        c.send();
                    }
                    c.wait(1);
                    if (c.robot)
                        c.robot->set_stop();
                    break;
                }
            }
        },
        choice == 5);
}
