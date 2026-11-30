#ifndef HIGHTORQUE_SERIAL_PORT_UTILS_HPP
#define HIGHTORQUE_SERIAL_PORT_UTILS_HPP

#include <algorithm>
#include <cctype>
#include <exception>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace hightorque_robot
{
namespace detail
{
inline bool parse_hex_field(const std::string& hardware_id,
                            const std::string& marker,
                            int& value)
{
    std::string upper = hardware_id;
    std::transform(upper.begin(), upper.end(), upper.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });

    const auto pos = upper.find(marker);
    if (pos == std::string::npos)
    {
        return false;
    }

    const auto begin = pos + marker.size();
    auto end = begin;
    while (end < upper.size() && std::isxdigit(static_cast<unsigned char>(upper[end])))
    {
        ++end;
    }
    if (end == begin)
    {
        return false;
    }

    try
    {
        value = std::stoi(upper.substr(begin, end - begin), nullptr, 16);
        return true;
    }
    catch (const std::exception&)
    {
        return false;
    }
}

inline bool parse_usb_vid_pid(const std::string& hardware_id, int& vid, int& pid)
{
    // Windows: USB\VID_CAF1&PID_FFFF\...
    if (parse_hex_field(hardware_id, "VID_", vid) &&
        parse_hex_field(hardware_id, "PID_", pid))
    {
        return true;
    }

    // Linux serial library: USB VID:PID=CAF1:FFFF SNR=...
    std::string upper = hardware_id;
    std::transform(upper.begin(), upper.end(), upper.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });
    const auto marker = upper.find("VID:PID=");
    if (marker == std::string::npos)
    {
        return false;
    }

    const auto vid_begin = marker + 8;
    const auto separator = upper.find(':', vid_begin);
    if (separator == std::string::npos)
    {
        return false;
    }
    auto pid_end = separator + 1;
    while (pid_end < upper.size() &&
           std::isxdigit(static_cast<unsigned char>(upper[pid_end])))
    {
        ++pid_end;
    }

    try
    {
        vid = std::stoi(upper.substr(vid_begin, separator - vid_begin), nullptr, 16);
        pid = std::stoi(upper.substr(separator + 1, pid_end - separator - 1), nullptr, 16);
        return true;
    }
    catch (const std::exception&)
    {
        return false;
    }
}

inline bool is_supported_board(const std::string& hardware_id, bool special_board)
{
    int vid = 0;
    int pid = 0;
    if (!parse_usb_vid_pid(hardware_id, vid, pid) || pid != 0xFFFF)
    {
        return false;
    }
    if (special_board)
    {
        return vid == 0xFAE1;
    }
    return vid == 0xCAF1 || vid == 0xCAE1;
}

inline std::vector<std::string> ports_by_usb_interface(
    const std::vector<std::pair<std::string, std::string>>& ports)
{
    std::vector<std::pair<int, std::string>> indexed;
    std::set<int> interfaces;
    for (const auto& port : ports)
    {
        int interface_number = 0;
        if (!parse_hex_field(port.second, "MI_", interface_number) ||
            !interfaces.insert(interface_number).second)
        {
            throw std::runtime_error(
                "Cannot map CAN ports to USB interfaces; configure robot.Serial_Ports "
                "or use --com explicitly");
        }
        indexed.emplace_back(interface_number, port.first);
    }
    std::sort(indexed.begin(), indexed.end());
    std::vector<std::string> result;
    for (const auto& entry : indexed)
    {
        result.push_back(entry.second);
    }
    return result;
}
}
}

#endif
