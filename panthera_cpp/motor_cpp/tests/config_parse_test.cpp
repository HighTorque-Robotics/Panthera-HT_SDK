#include "parse_robot_params.hpp"

#include <iostream>

#ifndef TEST_CONFIG_PATH
#error TEST_CONFIG_PATH must be provided by CMake
#endif
#ifndef TEST_SEVEN_CAN_CONFIG_PATH
#error TEST_SEVEN_CAN_CONFIG_PATH must be provided by CMake
#endif

int main()
{
    const RobotParams params = parseRobotParams(TEST_CONFIG_PATH);
    if (params.Seial_baudrate != 4000000)
    {
        std::cerr << "Unexpected baud rate" << std::endl;
        return 1;
    }
    if (params.Serial_Ports.size() != 2 ||
        params.Serial_Ports[0] != "COM5" ||
        params.Serial_Ports[1] != "COM6")
    {
        std::cerr << "Windows COM port list was not parsed correctly" << std::endl;
        return 1;
    }
    if (params.CANboards.size() != 1 ||
        params.CANboards.begin()->second.CANports.size() != 1)
    {
        std::cerr << "CAN topology was not parsed correctly" << std::endl;
        return 1;
    }

    const RobotParams seven_can = parseRobotParams(TEST_SEVEN_CAN_CONFIG_PATH);
    if (seven_can.CANboards.size() != 1 ||
        seven_can.CANboards.begin()->second.CANport_num != 7 ||
        seven_can.CANboards.begin()->second.CANports.size() != 7 ||
        seven_can.Serial_Ports.size() != 7)
    {
        std::cerr << "Seven-CAN topology was not parsed correctly" << std::endl;
        return 1;
    }
    int expected_serial_id = 1;
    for (const auto& port : seven_can.CANboards.begin()->second.CANports)
    {
        if (port.second.serial_id != expected_serial_id++)
        {
            std::cerr << "Seven-CAN serial mapping is not contiguous" << std::endl;
            return 1;
        }
    }
    return 0;
}
