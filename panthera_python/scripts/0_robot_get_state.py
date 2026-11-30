#!/usr/bin/env python3
"""
获取并打印机械臂关节角度信息
实时显示6个关节和夹爪的当前状态
"""
import time
_import_started = time.perf_counter()
from Panthera_lib import Panthera

def print_robot_state(robot):
    """打印机器人状态信息"""
    started = time.perf_counter()
    # 此接口内部已经发送请求，不需要再调用 motor_send_cmd。
    robot.send_get_motor_state_cmd()
    sent = time.perf_counter()
    # 接收线程异步更新缓存；这里留出响应时间，并非新数据到达的保证。
    time.sleep(0.02)
    positions = robot.get_current_pos()
    velocities = robot.get_current_vel()
    torque = robot.get_current_torque()
    states = robot.get_current_state()

    # 获取夹爪状态
    gripper_state = robot.get_current_state_gripper()
    fetched = time.perf_counter()
    
    print("\n" + "="*50)
    print("机械臂状态信息")
    print("="*50)
    
    # 打印6个关节信息
    for i in range(robot.motor_count):
        print(f"关节{i+1}: 位置={positions[i]:7.3f} rad, 速度={velocities[i]:7.3f} rad/s, 力矩={torque[i]:7.3f}, 模式={states[i].mode}, 故障码=0x{states[i].fault:02X}")
    
    # 打印夹爪信息
    if robot.has_gripper:
        print(f"夹爪:   位置={gripper_state.position:7.3f} rad, 速度={gripper_state.velocity:7.3f} rad/s, 模式={gripper_state.mode}, 故障码=0x{gripper_state.fault:02X}")
    else:
        print("夹爪: 未启用或未连接，已跳过")
    print(flush=True)
    printed = time.perf_counter()
    print(f"耗时: 请求={(sent-started)*1000:.1f} ms, "
          f"等待及取值={(fetched-sent)*1000:.1f} ms, "
          f"打印={(printed-fetched)*1000:.1f} ms", flush=True)

def main():
    print(f"依赖导入耗时: {time.perf_counter()-_import_started:.2f} s", flush=True)
    started = time.perf_counter()
    print("正在初始化机械臂……", flush=True)
    robot = Panthera()
    print(f"机械臂初始化耗时: {time.perf_counter()-started:.2f} s", flush=True)
    
    try:
        while True:
            cycle_started = time.perf_counter()
            print_robot_state(robot)
            # 将本轮耗时计入 0.5 秒周期；超时不追加等待、不追赶发送。
            time.sleep(max(0.0, 0.5 - (time.perf_counter() - cycle_started)))
            
    except KeyboardInterrupt:
        print("\n\n程序被中断")

if __name__ == "__main__":
    main()
