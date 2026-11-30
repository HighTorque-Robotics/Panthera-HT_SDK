cmake_minimum_required(VERSION 3.5)
project(hightorque_motor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

option(HIGHTORQUE_BUILD_EXAMPLES "Build motor SDK examples" ON)
option(HIGHTORQUE_BUILD_TESTS "Build hardware-independent SDK tests" ON)

if(NOT CMAKE_INSTALL_PREFIX)
  set(CMAKE_INSTALL_PREFIX ${CMAKE_BINARY_DIR}/install CACHE PATH "Install path prefix" FORCE)
endif()

set(VERSION_MAJOR 4)
set(VERSION_MINOR 4)
set(VERSION_PATCH 7)
set(PROJECT_VERSION ${VERSION_MAJOR}.${VERSION_MINOR}.${VERSION_PATCH})

set(LCM_BUILD_TOOLS OFF CACHE BOOL "Build bundled LCM command-line tools" FORCE)
set(LCM_ENABLE_EXAMPLES OFF CACHE BOOL "Build bundled LCM examples" FORCE)
add_subdirectory(third_part/lcm)
add_subdirectory(third_part/serial_cmake)

# 查找依赖库
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp AND NOT TARGET yaml-cpp)
    add_library(yaml-cpp ALIAS yaml-cpp::yaml-cpp)
endif()

find_package(Threads REQUIRED)

# ==================== hightorque_motor 库 ====================
# 电机底层驱动库

set(motor_SRCS
    src/serial_driver.cpp
    src/parse_robot_params.cpp
    src/hardware/motor.cpp
    src/hardware/canport.cpp
    src/hardware/canboard.cpp
    src/hardware/robot.cpp
    src/crc/crc8.cpp
    src/crc/crc16.cpp
)

add_library(hightorque_motor SHARED ${motor_SRCS})
target_compile_features(hightorque_motor PUBLIC cxx_std_17)

set_target_properties(hightorque_motor PROPERTIES
    WINDOWS_EXPORT_ALL_SYMBOLS ON
)

if(WIN32)
    target_compile_definitions(hightorque_motor PRIVATE
        _CRT_SECURE_NO_WARNINGS
        NOMINMAX
    )
    add_custom_command(TARGET hightorque_motor POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:serial_cmake>
            $<TARGET_FILE_DIR:hightorque_motor>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:lcm>
            $<TARGET_FILE_DIR:hightorque_motor>
    )
endif()

target_include_directories(hightorque_motor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/crc>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/hardware>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/msg>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/crc>
  $<INSTALL_INTERFACE:include/hardware>
  $<INSTALL_INTERFACE:include/motor_msg>
)

target_link_libraries(hightorque_motor
    PUBLIC
        lcm
        yaml-cpp
        serial_cmake
    PRIVATE
        Threads::Threads
)

# 设置库属性
set_target_properties(hightorque_motor PROPERTIES
    VERSION ${PROJECT_VERSION}
    SOVERSION ${VERSION_MAJOR}
    EXPORT_NAME hightorque_robot
    # Keep the C++ SDK self-contained when it is installed into a Conda
    # environment: lcm and serial_cmake are installed beside this library.
    PUBLIC_HEADER "include/hardware/robot.hpp;include/hardware/motor.hpp;include/hardware/canport.hpp;include/hardware/canboard.hpp;include/parse_robot_params.hpp;include/serial_struct.hpp;include/serial_driver.hpp;include/crc/crc8.hpp;include/crc/crc16.hpp;msg/motor_msg/motor_msg.hpp"
)

if(UNIX)
    set_property(TARGET hightorque_motor PROPERTY INSTALL_RPATH "$ORIGIN")
endif()

# ==================== 安装配置 ====================

install(TARGETS hightorque_motor
    EXPORT hightorque_motorTargets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    PUBLIC_HEADER DESTINATION include
)

install(DIRECTORY include/ DESTINATION include
    FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h")
install(DIRECTORY msg/motor_msg/ DESTINATION include/motor_msg
    FILES_MATCHING PATTERN "*.hpp" PATTERN "*.h")
install(DIRECTORY robot_param/ DESTINATION share/hightorque_robot/robot_param
    FILES_MATCHING PATTERN "*.yaml")

install(EXPORT hightorque_motorTargets
    FILE hightorque_robotTargets.cmake
    NAMESPACE hightorque_robot::
    DESTINATION lib/cmake/hightorque_robot
)

# CMake 配置文件
include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/hightorque_robotConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/hightorque_robotConfig.cmake
    INSTALL_DESTINATION lib/cmake/hightorque_robot
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/hightorque_robotConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY AnyNewerVersion
)

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/hightorque_robotConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/hightorque_robotConfigVersion.cmake
    DESTINATION lib/cmake/hightorque_robot
)

# ==================== 电机控制示例程序 ====================

if(HIGHTORQUE_BUILD_EXAMPLES)
add_executable(canboard_update example/canboard_update.cpp)
target_link_libraries(canboard_update hightorque_motor)

add_executable(motor_feedack example/motor_feedack.cpp)
target_link_libraries(motor_feedack hightorque_motor)

add_executable(motor_move_zero example/motor_move_zero.cpp)
target_link_libraries(motor_move_zero hightorque_motor)

add_executable(motor_run example/motor_run.cpp)
target_link_libraries(motor_run hightorque_motor)

add_executable(motor_msg_subscriber example/motor_msg_subscriber.cpp)
target_link_libraries(motor_msg_subscriber hightorque_motor)

add_executable(motor_set_zero example/motor_set_zero.cpp)
target_link_libraries(motor_set_zero hightorque_motor)

add_executable(parse_demo example/parse_demo.cpp)
target_link_libraries(parse_demo hightorque_motor)
endif()

if(HIGHTORQUE_BUILD_TESTS)
    enable_testing()
    add_executable(protocol_layout_test tests/protocol_layout_test.cpp)
    target_link_libraries(protocol_layout_test PRIVATE hightorque_motor)
    add_test(NAME protocol_layout_test COMMAND protocol_layout_test)

    add_executable(config_parse_test tests/config_parse_test.cpp)
    target_link_libraries(config_parse_test PRIVATE hightorque_motor)
    target_compile_definitions(config_parse_test PRIVATE
        TEST_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/tests/data/windows_motor.yaml"
        TEST_SEVEN_CAN_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/tests/data/windows_seven_can.yaml"
    )
    add_test(NAME config_parse_test COMMAND config_parse_test)

    add_executable(serial_port_utils_test tests/serial_port_utils_test.cpp)
    target_include_directories(serial_port_utils_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/hardware
    )
    add_test(NAME serial_port_utils_test COMMAND serial_port_utils_test)
endif()
