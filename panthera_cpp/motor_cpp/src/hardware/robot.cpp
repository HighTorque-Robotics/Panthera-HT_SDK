#include "robot.hpp"
#include "parse_robot_params.hpp"
#include "serial_port_utils.hpp"
#include "motor_msg/motor_msg.hpp"
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <iostream>
#include <iomanip>
#include <stdexcept>

namespace hightorque_robot
{
    robot::robot()
    {
        init_robot("../robot_param/robot_config.yaml");
    }

    robot::robot(const std::string& config_path)
    {
        init_robot(config_path);
    }

    robot::robot(const std::string& config_path, bool connect_hardware) : robot_params{}
    {
        if (connect_hardware) init_robot(config_path);
    }

    void robot::init_robot(const std::string& config_path)
    {
        auto config = YAML::LoadFile(config_path);
        std::cout << "robot_config: " << config["robot"]["robot_name"].as<std::string>() << std::endl;
        std::filesystem::path param_file(config_path);
        if (config["robot"]["param_file"])
        {
            param_file = std::filesystem::path(
                config["robot"]["param_file"].as<std::string>());
        }

        if (param_file.is_relative())
        {
            const std::filesystem::path config_dir =
                std::filesystem::absolute(std::filesystem::path(config_path)).parent_path();
            param_file = config_dir / param_file;
        }

        robot_params = parseRobotParams(param_file.lexically_normal().string());
        Seial_baudrate = robot_params.Seial_baudrate;
        robot_name = robot_params.robot_name;
        motor_timeout_ms = robot_params.motor_timeout_ms;
        CANboard_num = robot_params.CANboard_num;
        Serial_Type = robot_params.Serial_Type;
        canport_error_output_flag = robot_params.canport_error_output_flag;
        board_special_flag = robot_params.board_special_flag;

        if (motor_timeout_ms < 0 || motor_timeout_ms > 32760)
        {
            ROS_ERROR("The value of motor_timeout_ms is out of the valid range [0, 32760]");
            exit(-1);
        }
        
        std::cout << "\033[1;32mGot params SDK_version: v" << SDK_version2 << "\033[0m" << std::endl;
        std::cout << "\033[1;32mThe robot name is " << robot_name << "\033[0m" << std::endl;
        std::cout << "\033[1;32mThe robot has " << CANboard_num << " CANboards\033[0m" << std::endl;
        std::cout << "\033[1;32mThe Serial type is " << Serial_Type << "\033[0m" << std::endl;

        try
        {
        init_ser();
        auto it = robot_params.CANboards.begin();
        for (size_t i = 1; i <= CANboard_num; i++, it++)
        {
            CANboards.push_back(canboard(i, &ser, it->second, canport_error_output_flag));
        }

        for (canboard &cb : CANboards)
        {
            cb.push_CANport(&CANPorts);
        }
        for (canport *cp : CANPorts)
        {
            cp->puch_motor(&Motors);
        }
        set_port_motor_num(); // 设置通道上挂载的电机数，并获取主控板固件版本号
        if (slave_v >= COMBINE_VERSION(4, 1, 0))
        {
            canboard_fdcan_reset();
        }

        if (slave_v < COMBINE_VERSION(4, 0, 0))  // 检测电机连接是否正常
        {
            fun_v = fun_v1;
            check_motor_connection_position();   
        }
        else
        {
            fun_v = fun_v2;
            check_motor_connection_version();
        }

        if (motor_timeout_ms != 0)
        {
            set_timeout(motor_timeout_ms);
        }
        
        send_get_motor_state_cmd();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        catch (...)
        {
            cleanup_serial();
            CANboards.clear();
            CANPorts.clear();
            Motors.clear();
            throw;
        }

        this->lcm_en = false;
        error_check_flag = true;
        error_check_thread_ = std::thread(&robot::check_error, this);

        std::cout << "\033[1;32mThe robot has " << Motors.size() << " motors\033[0m" << std::endl;
        std::cout << "robot init" << std::endl;
    }


    robot::~robot()
    {
        this->lcm_en = false;
        if(pub_thread_.joinable())
        {
            pub_thread_.join();
        }

        error_check_flag = false;
        error_check_cv.notify_all();
        if(error_check_thread_.joinable())
        {
            error_check_thread_.join();
        }

        if (Motors.empty() && ser.empty()) return;
        if (robot_params.exit_motor_brake_flag)
        {
            set_brake();
            set_brake();
            set_brake();
            printf("motor brake\n");
        }
        else
        {
            set_stop();
            set_stop();
            set_reset();
            printf("motor stop\n");
        }
        cleanup_serial();
    }

    void robot::lcm_enable()
    {
        if(this->lcm_en == false)
        {
            this->lcm_en = true;
            lcm_ptr = std::make_shared<lcm::LCM>("udpm://239.255.76.67:7667?ttl=0");
            if (!lcm_ptr->good())
            {
                std::cerr << "\033[1;31m" << "LCM init error" << "\033[0m" << std::endl;
            }
            else
            {
                std::cout << std::endl <<  "LCM init success" << std::endl;
                pub_thread_ = std::thread(&robot::publishJointStates, this);
            }
        }
    }

    void robot::publishJointStates()
    {
        while(this->lcm_en)
        {
            motor_msg::motor_msg msg;
            for(int i = 0; i < 40; i++)
            {
                msg.motor_status[i] = 0;
            }
            msg.can1_num = 0;
            msg.can2_num = 0;
            msg.can3_num = 0;
            msg.can4_num = 0;
            if(CANPorts.size() > 0)
            {
                msg.can1_num = CANPorts[0]->get_motor_num();
            }
            if(CANPorts.size() > 1)
            {
                msg.can2_num = CANPorts[1]->get_motor_num();
            }
            if(CANPorts.size() > 2)
            {
                msg.can3_num = CANPorts[2]->get_motor_num();
            }
            if(CANPorts.size() > 3)
            {
                msg.can4_num = CANPorts[3]->get_motor_num();
            }
            int cnt = 0;
            for (motor *m : Motors)
            {    
                motor_back_t* data_ptr=m->get_current_motor_state();
                auto now = std::chrono::system_clock::now();
                auto now_time = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() / 1000.0;
                if(now_time - data_ptr->time < 0.1)
                {   
                    msg.motor_status[cnt] = data_ptr->position;
                }
                else
                {
                    msg.motor_status[cnt] = -999.0f;
                }
                cnt ++;
            }
            // Publish the joint state message
            lcm_ptr->publish("motor_msg", &msg);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    void robot::detect_motor_limit()
    {
        // 电机正常运行时检测是否超过限位，停机之后不检测
        if(!motor_position_limit_flag && !motor_torque_limit_flag)
        {
            for (motor *m : Motors)
            {
                if(m->pos_limit_flag)
                {                    
                    std::cerr << "\033[1;31m" << "robot pos limit, motor stop." << "\033[0m" << std::endl;
                    set_stop();
                    motor_position_limit_flag = m->pos_limit_flag;
                    break;
                }

                if(m->tor_limit_flag)
                {
                    std::cerr << "\033[1;31m" << "robot torque limit, motor stop." << "\033[0m" << std::endl;
                    set_stop();
                    motor_torque_limit_flag = m->tor_limit_flag;
                    break;
                }
            }            
        }
    }

    void robot::motor_send_cmd()
    {
        if(!motor_position_limit_flag && !motor_torque_limit_flag)
        {
            for (canboard &cb : CANboards)
            {
                cb.motor_send_cmd();
            }
        }
        
    }


    int robot::serial_pid_vid(const char *name)
    {
        for (const auto& port : serial::list_ports())
        {
            if (port.port != name)
            {
                continue;
            }

            return detail::is_supported_board(port.hardware_id, board_special_flag)
                       ? 1
                       : -3;
        }

        return -1;
    }


    std::vector<std::string> robot::list_serial_ports(const std::string& full_prefix)
    {
        std::vector<std::string> serial_ports;
#ifdef _WIN32
        std::vector<std::pair<std::string, std::string>> board_ports;
#endif
        for (const auto& port : serial::list_ports())
        {
            bool prefix_matches = full_prefix.empty() ||
                                  port.port.rfind(full_prefix, 0) == 0;
#ifdef _WIN32
            // Existing Linux configurations use /dev/ttyACM.  On Windows the
            // VID/PID match is authoritative and COM names must not be rejected.
            if (full_prefix.rfind("/dev/", 0) == 0)
            {
                prefix_matches = true;
            }
#endif
            if (prefix_matches)
            {
#ifdef _WIN32
                if (detail::is_supported_board(port.hardware_id, board_special_flag))
                {
                    board_ports.emplace_back(port.port, port.hardware_id);
                }
#else
                serial_ports.push_back(port.port);
#endif
            }
        }

#ifdef _WIN32
        // COM numbers are assigned by Windows; the USB interface identifies CAN order.
        return detail::ports_by_usb_interface(board_ports);
#else
        std::sort(serial_ports.begin(), serial_ports.end());
        std::reverse(serial_ports.begin(), serial_ports.end());
        return serial_ports;
#endif
    }


    void robot::cleanup_serial()
    {
        for (serial_driver *s : ser)
        {
            if (s)
            {
                s->set_run_flag(false);
                s->close();
            }
        }

        for (auto &thread : ser_recv_threads)
        {
            if (thread.joinable())
            {
                thread.join();
            }
        }
        ser_recv_threads.clear();

        for (serial_driver *s : ser)
        {
            delete s;
        }
        ser.clear();
    }


    void robot::init_ser()
    {
        cleanup_serial();
        str.clear();

        if (CANboard_num <= 0 ||
            static_cast<std::size_t>(CANboard_num) != robot_params.CANboards.size())
        {
            throw std::runtime_error(
                "CANboard_num does not match the number of CANboard entries");
        }

        std::size_t configured_can_ports = 0;
        for (const auto& board : robot_params.CANboards)
        {
            if (board.second.CANport_num < 0 ||
                static_cast<std::size_t>(board.second.CANport_num) != board.second.CANports.size())
            {
                throw std::runtime_error("CANport_num does not match the number of CANport entries");
            }
            configured_can_ports += board.second.CANports.size();
        }
        if (configured_can_ports == 0 || configured_can_ports > CAN_PORT_NUM_MAX)
        {
            throw std::runtime_error(
                "The SDK requires between 1 and " + std::to_string(CAN_PORT_NUM_MAX) +
                " configured CAN ports; found " + std::to_string(configured_can_ports));
        }

        std::vector<bool> serial_ids(configured_can_ports + 1, false);
        for (const auto& board : robot_params.CANboards)
        {
            for (const auto& port : board.second.CANports)
            {
                const int serial_id = port.second.serial_id;
                if (serial_id <= 0 ||
                    static_cast<std::size_t>(serial_id) > configured_can_ports)
                {
                    throw std::runtime_error(
                        "serial_id must be contiguous in the range 1.." +
                        std::to_string(configured_can_ports));
                }
                if (serial_ids[serial_id])
                {
                    throw std::runtime_error("Duplicate serial_id " +
                                             std::to_string(serial_id));
                }
                serial_ids[serial_id] = true;
            }
        }

        if (!robot_params.Serial_Ports.empty())
        {
            str = robot_params.Serial_Ports;
            if (str.size() != configured_can_ports)
            {
                throw std::runtime_error(
                    "Serial_Ports must contain exactly one COM port for each configured CAN port");
            }
            std::cout << "Using configured serial ports:" << std::endl;
            for (const auto& port : str)
            {
                std::cout << "  " << port << std::endl;
            }
        }
        else
        {
            const std::vector<std::string> ports = list_serial_ports(Serial_Type);
            std::cout << "Serial Port List: " << std::endl;
            for (const std::string& port : ports)
            {
                if (serial_pid_vid(port.c_str()) > 0)
                {
                    std::cout << "Serial Port" << str.size() << " = " << port << std::endl;
                    str.push_back(port);
                }
            }
        }

        if (str.size() < configured_can_ports)
        {
            throw std::runtime_error(
                "Not enough communication-board serial ports; configured " +
                std::to_string(configured_can_ports) + " CAN ports but found " +
                std::to_string(str.size()) +
                " serial ports. Configure robot.Serial_Ports explicitly on Windows.");
        }

        for (std::size_t serial_index = 0; serial_index < configured_can_ports;
             ++serial_index)
        {
            serial_driver *s = new serial_driver(
                &str[serial_index], Seial_baudrate, canport_error_output_flag);
            if (s->is_serial_error())
            {
                delete s;
                cleanup_serial();
                throw std::runtime_error("Unable to open serial port " + str[serial_index]);
            }
            ser.push_back(s);
            ser_recv_threads.push_back(
                std::thread(&serial_driver::recv_1for6_42, s));
        }
    }

    typedef enum{
        error_check = 0,    // 正常
        error_clear,        // 报错，清理     
        error_wait_dev,     // 报错，等待设备
        error_reconnect,    // 报错，重连
    }error_run_state_e;

    void robot::check_error(void)
    {
        std::mutex robot_mutex;
        error_run_state_e last_error_run_state = error_reconnect;
        error_run_state_e error_run_state = error_check;
        while(error_check_flag)
        {
            switch(error_run_state)
            {
                case 0:
                {
                    bool serial_error = false;
                    for (serial_driver *s : ser)
                    {
                        if (s->is_serial_error())
                        {
                            serial_error = true;
                            break;
                        }
                    }
                    if(serial_error)
                    {
                        serial_error = false;
                        error_run_state = error_clear;
                        std::cerr << "\033[1;31mSerial error\033[0m" << std::endl;
                    }
                }
                break;
                case error_clear:
                {
                    std::lock_guard<std::mutex> lock(robot_mutex);
                    cleanup_serial();
                    CANboards.clear();
                    CANPorts.clear();
                    Motors.clear();
                    error_run_state = error_wait_dev;
                    std::cerr << "\033[1;31mclear obj and thread\033[0m" << std::endl;
                }
                break;
                case error_wait_dev:
                {
                    int exist_num = this->check_serial_dev_exist(8);
                    int required_ports = 0;
                    for (const auto& board : robot_params.CANboards)
                    {
                        for (const auto& port : board.second.CANports)
                        {
                            required_ports = std::max(required_ports, port.second.serial_id);
                        }
                    }
                    std::cerr << "\033[1;31mfind "  << exist_num << " device(s)\033[0m" << std::endl;
                    if (exist_num < required_ports)
                    {
                        std::cerr << "\033[1;31mCannot find all configured motor serial ports; expected "
                                  << required_ports << ". Please check the USB connection.\033[0m"
                                  << std::endl;
                    }
                    else
                    {
                        std::cout << "file all diveces" << std::endl;
                        error_run_state = error_reconnect;
                        std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    }
                }
                break;
                case error_reconnect:
                {
                    std::cerr << "\033[1;31mreconnect start \033[0m" << std::endl;
                    try
                    {
                        this->init_ser();
                        auto it = robot_params.CANboards.begin();
                        for (size_t i = 1; i <= CANboard_num; i++, it++)
                        {
                            CANboards.push_back(canboard(i, &ser, it->second, canport_error_output_flag));
                        }

                        for (canboard &cb : CANboards)
                        {
                            cb.push_CANport(&CANPorts);
                        }
                        for (canport *cp : CANPorts)
                        {
                            cp->puch_motor(&Motors);
                        }
                        set_port_motor_num();
                        check_motor_connection_version();
                        error_run_state = error_check;
                        std::cerr << "\033[1;31mreconnect end\033[0m" << std::endl;
                    }
                    catch (const std::exception& e)
                    {
                        cleanup_serial();
                        CANboards.clear();
                        CANPorts.clear();
                        Motors.clear();
                        error_run_state = error_wait_dev;
                        std::cerr << "\033[1;31mReconnect failed: " << e.what()
                                  << "\033[0m" << std::endl;
                    }
                }
                break;
                default:
                break;
            }
            // std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            std::unique_lock<std::mutex> lock(error_check_mutex);
            if (error_check_cv.wait_for(lock, std::chrono::milliseconds(1000), 
                [this]{ return !error_check_flag; })) {
                // 收到退出信号，立即退出
                break;
            }
            // only state chaged, print state.
            if(error_run_state != last_error_run_state)
            {
                last_error_run_state = error_run_state;
                std::cout << "error_run_state = " << error_run_state << std::endl;
            }
        }
    }

    int robot::check_serial_dev_exist(int file_num)
    {
        (void)file_num;
        std::cout << "check serial dev exist" << std::endl;
        int exist_num = 0;
        if (!robot_params.Serial_Ports.empty())
        {
            const auto available = serial::list_ports();
            for (const auto& configured : robot_params.Serial_Ports)
            {
                const auto found = std::find_if(
                    available.begin(), available.end(),
                    [&configured](const serial::PortInfo& info) {
                        return info.port == configured;
                    });
                if (found != available.end())
                {
                    ++exist_num;
                    std::cout << "exist: " << configured << std::endl;
                }
            }
            return exist_num;
        }

        const auto ports = list_serial_ports(Serial_Type);
        for (const auto& port : ports)
        {
            if (serial_pid_vid(port.c_str()) > 0)
            {
                ++exist_num;
                std::cout << "exist: " << port << std::endl;
            }
        }
        std::cout << "exist_num = " << exist_num << std::endl;
        return exist_num;
    }


    /**
     * @brief 设置每个通道的电机数量，并查询主控板固件版本
     */
    void robot::set_port_motor_num()
    {
        for (canboard &cb : CANboards)
        {
            slave_v = cb.set_port_motor_num();
        }
    }
    
    
    void robot::send_get_motor_state_cmd()
    {
        if (fun_v >= fun_v4)
        {
            for (canboard &cb : CANboards)
            {
                cb.send_get_motor_state_cmd2();
            }
        }
        else if (fun_v >= fun_v2)
        {
            for (canboard &cb : CANboards)
            {
                cb.send_get_motor_state_cmd();
            }
        }
        else
        {
            for (motor *m : Motors)
            {
                m->velocity(0.0f);
            }
            motor_send_cmd();
        }
    }


    void robot::send_get_motor_version_cmd()
    {
        if (slave_v < COMBINE_VERSION(4, 0, 0))
        {
            std::cerr << "\033[1;31m << The current communication board does not support this function!!! << \033[0m" << std::endl;
            exit(0);
        }

        for (canboard &cb : CANboards)
        {
            cb.send_get_motor_version_cmd();
        }
    }


    void robot::motor_version_detection()
    {
        uint16_t v_min = 0xFFFF;
        uint16_t v_max = 0;
        uint16_t i = 0;

        std::cout << "---------------motor version---------------------" << std::endl;
        for (motor *m : Motors)
        {
            const auto v = m->get_version();
            printf("motors[%02d]: id:%02d v%d.%d.%d\r\n", i++, v->id, v->major, v->minor, v->patch);
            const uint16_t v_new = COMBINE_VERSION(v->major, v->minor, v->patch);
            if (v_min > v_new && v_new != 0)
            {
                v_min = v_new;
            }

            if (v_max < v_new)
            {
                v_max = v_new;
            }
        }
        std::cout << "-------------------------------------------------" << std::endl;

        if (v_min >= COMBINE_VERSION(4, 4, 6))
        {
            fun_v = fun_v5;
        }
        else if (v_min >= COMBINE_VERSION(4, 2, 3))
        {
            fun_v = fun_v4;
        }
        else if (v_min >= COMBINE_VERSION(4, 2, 2))
        {
            fun_v = fun_v3;
        }
        else if (v_min >= COMBINE_VERSION(4, 2, 0))
        {
            fun_v = fun_v2;
        }
        else
        {
            fun_v = fun_v1;
        }

        for (canboard &cb : CANboards)
        {
            cb.set_fun_v(fun_v, v_min);
        }

        printf("fun_v = %d, motor_min_v = %d.%d.%d, motor_max_v = %d.%d.%d\n", fun_v, 
            GET_MAJOR_VERSION(v_min), GET_MINOR_VERSION(v_min), GET_PATCH_VERSION(v_min),
            GET_MAJOR_VERSION(v_max), GET_MINOR_VERSION(v_max), GET_PATCH_VERSION(v_max));
        
        if (slave_v < COMBINE_VERSION(4, 7, 0) || v_max < COMBINE_VERSION(4, 6, 0))
        {
            return;
        }

        check_tqe_adjust_flag();
    }

    void robot::send_get_tqe_adjust_flag_cmd()
    {
        for (canboard &cb : CANboards)
        {
            cb.send_get_tqe_adjust_flag_cmd();
        }
    }


    void robot::check_tqe_adjust_flag()
    {
        int t = 0;
        std::vector<int> board;
        std::vector<int> port;
        std::vector<int> id;

        printf("Check the torque adjustment mark\n");
        while (t++ < 20)
        {
            send_get_tqe_adjust_flag_cmd();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            std::vector<int>().swap(board);
            std::vector<int>().swap(port);
            std::vector<int>().swap(id);
            for (motor *m : Motors)
            {
                cdc_rx_motor_version_s* v = m->get_version();
                uint8_t tqe_flag = m->get_tqe_adjust_flag();

                if (COMBINE_VERSION(v->major, v->minor, v->patch) >= COMBINE_VERSION(4, 6, 0) && tqe_flag == 0xFF)
                {
                    board.push_back(m->get_motor_belong_canboard());
                    port.push_back(m->get_motor_belong_canport());
                    id.push_back(m->get_motor_id());
                }
                else if (tqe_flag == 1)
                {
                    m->set_type(mNone);
                }
            }

            if (id.size() == 0)
            {
                break;
            }

            if (t % 5 == 0)
            {
                ROS_INFO(".");
            }
        }

        if (id.size() != 0)
        {
            for (int i = 0; i < id.size(); i++)
            {
                ROS_ERROR("CANboard(%d) CANport(%d) id(%d) Motor Failed to read torque adjust flag!!!", board[i], port[i], id[i]);
            }
            std::this_thread::sleep_for(std::chrono::seconds(3));
        }
    }


    void robot::check_motor_connection_version()
    {
        int t = 0;
        int num = 0;
        std::vector<int> board;
        std::vector<int> port;
        std::vector<int> id;

        std::cout << "Detecting motor connection" << std::endl;
        while (t++ < 20)
        {
            send_get_motor_version_cmd();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            num = 0;
            std::vector<int>().swap(board);
            std::vector<int>().swap(port);
            std::vector<int>().swap(id);
            for (motor *m : Motors)
            {
                cdc_rx_motor_version_s *v = m->get_version();
                if (v->major != 0)
                {
                    ++num;
                }
                else
                {
                    board.push_back(m->get_motor_belong_canboard());
                    port.push_back(m->get_motor_belong_canport());
                    id.push_back(m->get_motor_id());
                }
            }

            if (num == Motors.size())
            {
                break;
            }

            if (t % 100 == 0)
            {
                std::cout << "." << std::endl;
            }
        }

        if (num == Motors.size())
        {
            std::cout << "\033[1;32mAll motor connections are normal\033[0m" << std::endl;
        }
        else
        {
            for (int i = 0; i < Motors.size() - num; i++)
            {
                std::cerr << "\033[1;31m" << "CANboard(" << board[i] << ") CANport(" << port[i] << ") id(" << id[i] << ") Motor connection disconnected!!!" << "\033[0m" << std::endl;
            }
            std::this_thread::sleep_for(std::chrono::seconds(3));
        }
        motor_version_detection();
    }


    void robot::check_motor_connection_position()
    {
        int t = 0;
        int num = 0;
        std::vector<int> board;
        std::vector<int> port;
        std::vector<int> id;
        ROS_INFO("Detecting motor connection");
        while (t++ < 2000)
        {
            send_get_motor_state_cmd();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));

            num = 0;
            std::vector<int>().swap(board);
            std::vector<int>().swap(port);
            std::vector<int>().swap(id);
            for (motor *m : Motors)
            {
                if (m->get_current_motor_state()->position != 999.0f)
                {
                    ++num;
                }
                else
                {
                    board.push_back(m->get_motor_belong_canboard());
                    port.push_back(m->get_motor_belong_canport());
                    id.push_back(m->get_motor_id());
                }
            }

            if (num == Motors.size())
            {
                break;
            }

            if (t % 1000 == 0)
            {
                std::cout << "." << std::endl;
            }
        }

        if (num == Motors.size())
        {
            std::cout << "\033[1;32mAll motor connections are normal\033[0m" << std::endl;
        }
        else
        {
            for (int i = 0; i < Motors.size() - num; i++)
            {
                std::cerr << "\033[1;31m" << "CANboard(" << board[i] << ") CANport(" << port[i] << ") id(" << id[i] << ") Motor connection disconnected!!!" << "\033[0m" << std::endl;
            }
            std::this_thread::sleep_for(std::chrono::seconds(3));
        }
    }

    void robot::set_brake()
    {
        for (canboard &cb : CANboards)
        {
            cb.set_brake();
        }
        motor_send_cmd();
    }

    void robot::set_stop()
    {
        for (canboard &cb : CANboards)
        {
            cb.set_stop();
        }
        motor_send_cmd();
    }


    void robot::set_reset()
    {
        for (canboard &cb : CANboards)
        {
            cb.set_reset();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }


    void robot::set_reset_zero()
    {
        for (canboard &cb : CANboards)
        {
            cb.set_reset_zero();
        }
    }


    void robot::set_reset_zero(std::initializer_list<int> motors)
    {
        for (auto const &motor : motors)
        {
            
            int board_id = Motors[motor]->get_motor_belong_canboard() - 1;
            int port_id = Motors[motor]->get_motor_belong_canport() - 1;
            int motor_id = Motors[motor]->get_motor_id();
            std::cout << board_id << ", " << port_id << ", " << motor_id << std::endl;

            set_reset();
            
            std::cout << "Motor " << motor << " settings have been successfully restored. Initiating zero position reset." << std::endl;
            if (CANPorts[port_id]->set_reset_zero(motor_id) == 0)
            {
                std::cout << "Motor " << motor << " reset to zero position successfully, awaiting settings save." << std::endl;
                if (CANPorts[port_id]->set_conf_write(motor_id) == 0)
                {
                    std::cout << "Motor " << motor << " settings saved successfully." << std::endl;
                }
                else
                {
                    std::cerr << "\033[1;31m << Motor " << motor << " settings saved failed. << \033[0m" << std::endl;
                }
            }
            else
            {
                std::cerr << "Motor " << motor << " reset to zero position failed." << std::endl;
            }
        }
    }


    void robot::set_timeout(int16_t t_ms)
    {
        for (int i = 0; i < 5; i++)
        {
            for (canboard &cb : CANboards)
            {
                cb.set_time_out(t_ms);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    void robot::set_timeout(uint8_t portx, int16_t t_ms)
    {
        for (int i = 0; i < 5; i++)
        {
            CANboards[0].set_time_out(portx, t_ms);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    void robot::canboard_bootloader()
    {
        for (canboard &cb : CANboards)
        {
            cb.canboard_bootloader();
        }
    }

    void robot::canboard_fdcan_reset()
    {
        std::cout << "canboard fdcan reset" << std::endl;
        for (canboard &cb : CANboards)
        {
            cb.canboard_fdcan_reset();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}
