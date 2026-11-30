cmake_minimum_required(VERSION 3.5)
project(panthera_robot)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(PANTHERA_BUILD_EXAMPLES "Build Panthera robot examples" ON)
option(PANTHERA_BUILD_TESTS "Build hardware-free Panthera math tests" OFF)

# ==================== 查找依赖 ====================

# 查找 motor_cpp 库
# 如果 motor_cpp 已安装，使用 find_package
# 否则，直接添加子目录
set(MOTOR_CPP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../motor_cpp")

if(EXISTS "${MOTOR_CPP_DIR}/CMakeLists.txt")
    message(STATUS "Using motor_cpp from: ${MOTOR_CPP_DIR}")
    add_subdirectory(${MOTOR_CPP_DIR} ${CMAKE_CURRENT_BINARY_DIR}/motor_cpp)
else()
    message(FATAL_ERROR "motor_cpp not found at ${MOTOR_CPP_DIR}")
endif()

# 查找其他依赖库
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp AND NOT TARGET yaml-cpp)
    add_library(yaml-cpp ALIAS yaml-cpp::yaml-cpp)
endif()

# 查找 Pinocchio 库（用于重力补偿等动力学计算）- 必需依赖
# 添加 Pinocchio 的安装路径（robotpkg 安装在 /opt/openrobots）
if(UNIX)
    list(APPEND CMAKE_PREFIX_PATH /opt/openrobots/lib/cmake /opt/openrobots)
endif()
find_package(pinocchio REQUIRED)

# ==================== panthera_robot 库 ====================
# 机械臂高级控制库

set(panthera_SRCS
    src/panthera/Panthera.cpp
    src/panthera/TrajectoryStudio.cpp
)

add_library(panthera_robot SHARED ${panthera_SRCS})
target_compile_features(panthera_robot PUBLIC cxx_std_17)

set_target_properties(panthera_robot PROPERTIES
    WINDOWS_EXPORT_ALL_SYMBOLS ON
)

if(WIN32)
    target_compile_definitions(panthera_robot
        PUBLIC
        _USE_MATH_DEFINES
        NOMINMAX
        PRIVATE
        _CRT_SECURE_NO_WARNINGS
    )
endif()

# 头文件路径
target_include_directories(panthera_robot PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${MOTOR_CPP_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# 链接库
target_link_libraries(panthera_robot
    PUBLIC
        hightorque_motor
        yaml-cpp
        pinocchio::pinocchio
)

message(STATUS "Pinocchio found - gravity compensation enabled")

# 设置库属性
set_target_properties(panthera_robot PROPERTIES
    VERSION 1.0.0
    SOVERSION 1
    PUBLIC_HEADER "include/panthera/Panthera.hpp;include/panthera/SignalHandler.hpp"
)

if(UNIX)
    set_property(TARGET panthera_robot PROPERTY INSTALL_RPATH "$ORIGIN")
endif()

# ==================== 安装配置 ====================

install(TARGETS panthera_robot
    EXPORT panthera_robotTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    PUBLIC_HEADER DESTINATION include
)

install(DIRECTORY include/ DESTINATION include
    FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h")
install(FILES include/panthera/third_party/LICENSE.json.MIT DESTINATION share/licenses/panthera_robot)

install(EXPORT panthera_robotTargets
    FILE panthera_robotTargets.cmake
    NAMESPACE panthera_robot::
    DESTINATION lib/cmake/panthera_robot
)

# CMake 配置文件
include(CMakePackageConfigHelpers)

configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/panthera_robotConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/panthera_robotConfig.cmake
    INSTALL_DESTINATION lib/cmake/panthera_robot
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/panthera_robotConfigVersion.cmake
    VERSION 1.0.0
    COMPATIBILITY AnyNewerVersion
)

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/panthera_robotConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/panthera_robotConfigVersion.cmake
    DESTINATION lib/cmake/panthera_robot
)

# 安装配置文件和URDF
install(DIRECTORY robot_param/ DESTINATION share/panthera_robot/robot_param
    FILES_MATCHING PATTERN "*.yaml")
install(DIRECTORY Panthera-HT_description/ DESTINATION share/panthera_robot/Panthera-HT_description)

# ==================== 机械臂控制示例程序 ====================
if(PANTHERA_BUILD_TESTS)
    enable_testing()
    add_executable(panthera_math_test tests/PantheraMathTest.cpp)
    target_link_libraries(panthera_math_test PRIVATE panthera_robot)
    add_test(NAME panthera_math COMMAND panthera_math_test "${CMAKE_CURRENT_SOURCE_DIR}/robot_param/Follower.yaml")
endif()

# 定义所有示例程序
if(PANTHERA_BUILD_EXAMPLES)
set(EXAMPLES
    0_robot_get_state
    0_robot_set_zero
    1_PosVel_control
    1_Vel_control
    1_Joints_Sync_Arrival_control
    1_forward_kinematics_test
    1_inverse_kinematics_test
    1_PD_control
    2_gravity_compensation_control
    2_gravity_friction_compensation_control
    2_inv_PosVel_control
    2_Jointimpendence_control_with_gra_pd
    2_Jointimpendence_control_with_gra_fri_pd
    3_gravity_compensation_with_fk
    3_interpolation_control_zeroVel
    3_interpolation_control_nozeroVel
    3_sin_trajectory_control
    4_impedance_trajectory_control_with_gra_pd
    5_record_trajectory
    5_replay_trajectory
    5_teleop_control
    6_moveL_pos_control
    6_moveL_rotate_control
    7_keyboard_cartesian_pos_control
    7_keyboard_cartesian_vel_control
    3_sin_trajectory_control_with_plot
    1_Joint_PD_control
    1_Joint_PosVel_control
    1_Joint_Vel_control
    1_moveJ_control
)

# 为每个示例创建可执行文件
foreach(EXAMPLE ${EXAMPLES})
    add_executable(${EXAMPLE} example/${EXAMPLE}.cpp)

    if(WIN32)
        target_link_libraries(${EXAMPLE} user32)
    endif()
    # 链接库
    target_link_libraries(${EXAMPLE}
        panthera_robot
    )
endforeach()
endif()

# Test the example argument/configuration layer without opening a serial port.
if(PANTHERA_BUILD_TESTS)
    add_executable(example_com_test tests/example_com_test.cpp)
    target_link_libraries(example_com_test PRIVATE panthera_robot)
endif()

# 打印信息
message(STATUS "Building Panthera Robot SDK")
message(STATUS "Motor SDK path: ${MOTOR_CPP_DIR}")
message(STATUS "Pinocchio found - building all examples with gravity compensation")
if(PANTHERA_BUILD_EXAMPLES)
    list(LENGTH EXAMPLES EXAMPLE_COUNT)
    message(STATUS "Total examples: ${EXAMPLE_COUNT}")
endif()

if(PANTHERA_BUILD_EXAMPLES)
    add_executable(motor_01_motor_get_status example/motor_example/01_motor_get_status.cpp)
    target_link_libraries(motor_01_motor_get_status PRIVATE panthera_robot)
    add_executable(motor_02_position_control example/motor_example/02_position_control.cpp)
    target_link_libraries(motor_02_position_control PRIVATE panthera_robot)
    add_executable(motor_03_velocity_control example/motor_example/03_velocity_control.cpp)
    target_link_libraries(motor_03_velocity_control PRIVATE panthera_robot)
    add_executable(motor_04_torque_control example/motor_example/04_torque_control.cpp)
    target_link_libraries(motor_04_torque_control PRIVATE panthera_robot)
    add_executable(motor_05_voltage_control example/motor_example/05_voltage_control.cpp)
    target_link_libraries(motor_05_voltage_control PRIVATE panthera_robot)
    add_executable(motor_06_current_control example/motor_example/06_current_control.cpp)
    target_link_libraries(motor_06_current_control PRIVATE panthera_robot)
    add_executable(motor_07_pos_vel_maxtorque_control example/motor_example/07_pos_vel_maxtorque_control.cpp)
    target_link_libraries(motor_07_pos_vel_maxtorque_control PRIVATE panthera_robot)
    add_executable(motor_08_pos_vel_torque_kp_kd_control example/motor_example/08_pos_vel_torque_kp_kd_control.cpp)
    target_link_libraries(motor_08_pos_vel_torque_kp_kd_control PRIVATE panthera_robot)
    add_executable(motor_09_set_zero example/motor_example/09_set_zero.cpp)
    target_link_libraries(motor_09_set_zero PRIVATE panthera_robot)
endif()

if(PANTHERA_BUILD_EXAMPLES)
    add_executable(motor_motor_control example/motor_example/motor_control.cpp)
    target_link_libraries(motor_motor_control PRIVATE panthera_robot)
    add_executable(5_trajectory_gui example/5_trajectory_gui.cpp)
    target_link_libraries(5_trajectory_gui PRIVATE panthera_robot ws2_32)
    configure_file(example/trajectory_studio.html ${CMAKE_CURRENT_BINARY_DIR}/trajectory_studio.html COPYONLY)
endif()

if(WIN32 AND PANTHERA_BUILD_EXAMPLES)
    get_property(example_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
    foreach(example_target IN LISTS example_targets)
        get_target_property(example_type ${example_target} TYPE)
        if(example_type STREQUAL "EXECUTABLE" AND NOT example_target STREQUAL "panthera_math_test" AND NOT example_target STREQUAL "example_com_test")
            target_sources(${example_target} PRIVATE example/WindowsExampleRuntime.cpp)
            target_link_options(${example_target} PRIVATE shell32.lib user32.lib comdlg32.lib)
            target_compile_options(${example_target} PRIVATE /utf-8)
        endif()
    endforeach()
endif()
