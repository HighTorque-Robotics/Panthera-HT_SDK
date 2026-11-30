#include "example_com_options.hpp"
#include "robot.hpp"
#include <iostream>


int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    hightorque_robot::robot rb(panthera_example::config("../robot_param/robot_config.yaml"));
    rb.lcm_enable();

    rb.canboard_bootloader();  // 进入烧录模式
}

