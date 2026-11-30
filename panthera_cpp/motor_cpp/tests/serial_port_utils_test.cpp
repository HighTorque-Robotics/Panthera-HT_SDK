#include "serial_port_utils.hpp"

#include <iostream>
#include <stdexcept>
#include <vector>

int main()
{
    int vid = 0;
    int pid = 0;
    if (!hightorque_robot::detail::parse_usb_vid_pid(
            "USB\\VID_CAF1&PID_FFFF\\ABC", vid, pid) ||
        vid != 0xCAF1 || pid != 0xFFFF)
    {
        std::cerr << "Windows VID/PID parsing failed" << std::endl;
        return 1;
    }

    if (!hightorque_robot::detail::parse_usb_vid_pid(
            "USB VID:PID=cae1:ffff SNR=ABC", vid, pid) ||
        vid != 0xCAE1 || pid != 0xFFFF)
    {
        std::cerr << "Linux VID/PID parsing failed" << std::endl;
        return 1;
    }

    if (!hightorque_robot::detail::is_supported_board(
            "USB\\VID_FAE1&PID_FFFF\\ABC", true) ||
        hightorque_robot::detail::is_supported_board(
            "USB\\VID_FAE1&PID_FFFF\\ABC", false) ||
        hightorque_robot::detail::is_supported_board(
            "USB\\VID_CAF1&PID_0001\\ABC", false) ||
        hightorque_robot::detail::is_supported_board("n/a", false))
    {
        std::cerr << "Communication-board filtering failed" << std::endl;
        return 1;
    }

    const auto ordered = hightorque_robot::detail::ports_by_usb_interface({
        {"COM3", "USB\\VID_CAF1&PID_FFFF&MI_04"},
        {"COM7", "USB\\VID_CAF1&PID_FFFF&MI_00"},
        {"COM4", "USB\\VID_CAF1&PID_FFFF&MI_02"},
    });
    if (ordered != std::vector<std::string>{"COM7", "COM4", "COM3"})
    {
        std::cerr << "USB interface order was not preserved" << std::endl;
        return 1;
    }
    const auto seven = hightorque_robot::detail::ports_by_usb_interface({
        {"COM3", "USB\\VID_CAF1&PID_FFFF&MI_0C"},
        {"COM4", "USB\\VID_CAF1&PID_FFFF&MI_0A"},
        {"COM5", "USB\\VID_CAF1&PID_FFFF&MI_08"},
        {"COM6", "USB\\VID_CAF1&PID_FFFF&MI_06"},
        {"COM7", "USB\\VID_CAF1&PID_FFFF&MI_00"},
        {"COM8", "USB\\VID_CAF1&PID_FFFF&MI_02"},
        {"COM9", "USB\\VID_CAF1&PID_FFFF&MI_04"},
    });
    if (seven != std::vector<std::string>{"COM7", "COM8", "COM9", "COM6",
                                           "COM5", "COM4", "COM3"})
    {
        std::cerr << "Seven-CAN USB interface mapping failed" << std::endl;
        return 1;
    }
    try
    {
        hightorque_robot::detail::ports_by_usb_interface({
            {"COM3", "USB\\VID_CAF1&PID_FFFF"},
        });
        std::cerr << "Missing interface ID should require explicit COM mapping" << std::endl;
        return 1;
    }
    catch (const std::runtime_error&)
    {
    }
    try
    {
        hightorque_robot::detail::ports_by_usb_interface({
            {"COM3", "USB\\VID_CAF1&PID_FFFF&MI_00"},
            {"COM7", "USB\\VID_CAF1&PID_FFFF&MI_00"},
        });
        std::cerr << "Duplicate interface ID should require explicit COM mapping" << std::endl;
        return 1;
    }
    catch (const std::runtime_error&)
    {
    }
    return 0;
}
