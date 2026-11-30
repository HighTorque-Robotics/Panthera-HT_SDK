#include "serial_struct.hpp"

#include <cstddef>
#include <cstdint>
#include <iostream>

static_assert(sizeof(fdcan_fault_t) == 1, "FDCAN status must be one byte");
static_assert(sizeof(motor_pos_vel_tqe_s) == 6, "Protocol layout changed");
static_assert(sizeof(motor_pos_vel_tqe_kp_kd_s) == 10, "Protocol layout changed");
static_assert(sizeof(motor_pos_vel_kp_kd_s) == 8, "Protocol layout changed");
static_assert(sizeof(cdc_rx_motor_state_s) == 7, "Protocol layout changed");
static_assert(sizeof(cdc_rx_motor_state2_s) == 9, "Protocol layout changed");
static_assert(sizeof(cdc_rx_motor_version_s) == 4, "Protocol layout changed");
static_assert(sizeof(cdc_rx_fdcan_state_s) == 3, "Protocol layout changed");
static_assert(sizeof(cdc_tr_message_head_data_s) == 7, "Protocol layout changed");
static_assert(sizeof(cdc_tr_message_data_s) == CDC_TR_MESSAGE_DATA_LEN,
              "Protocol payload must remain 256 bytes");
static_assert(sizeof(cdc_tr_message_s) == CDC_TR_MESSAGE_DATA_LEN + 7,
              "Protocol frame layout changed");
static_assert(offsetof(cdc_tr_message_head_data_s, crc16) == 5,
              "CRC16 field offset changed");

int main()
{
    unsigned char test[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    if (Get_CRC8_Check_Sum(test, sizeof(test), 0xFF) != 0x0B)
    {
        std::cerr << "CRC8 regression" << std::endl;
        return 1;
    }
    if (crc_ccitt(0xFFFF, test, sizeof(test)) != 0x6F91)
    {
        std::cerr << "CRC16 regression" << std::endl;
        return 1;
    }
    return 0;
}
