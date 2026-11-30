#include "example_com_options.hpp"
#include "robot.hpp"
#include <iostream>

#include <csignal>
#include <atomic>
#include <chrono>
#include <thread>


std::atomic<bool> exitFlag(false);
void signalHandler(int signum) 
{
    exitFlag.store(true);
}


int main(int argc, char **argv) {
    if (!panthera_example::arguments(argc, argv)) return 2;
    std::signal(SIGINT, signalHandler);
    hightorque_robot::robot rb(panthera_example::config("../robot_param/robot_config.yaml"));
    rb.lcm_enable();

    rb.set_reset_zero();  // 全部电机重置零位

    while(!exitFlag.load())
    {
        rb.send_get_motor_state_cmd();  // 不控制电机，查询电机状态

        for (motor *m : rb.Motors)
        {
            motor_back_t motor = *m->get_current_motor_state();  // 从缓存中获取电机状态
            printf("ID: %2d, mode: %2d, fluat: %2d, pos: %2.3f, vel: %2.3f, tor: %2.3f\n", motor.ID, motor.mode, motor.fault, motor.position, motor.velocity, motor.torque);
            // printf(".2f  ", motor.position);
        }
        // printf("\n");
        
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}