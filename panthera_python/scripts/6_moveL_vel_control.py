#!/usr/bin/env python3
"""参考 6_moveL_pos_control.py，以 Joint_Vel 实现闭环 moveL。

在已配置 SDK 的 Python 环境中运行：python 6_moveL_vel_control.py
位置单位 m，角度 rad，速度 rad/s；位置和姿态均相对于基座坐标系。
初始化使用位置模式；moveL 内部仅发送关节速度，不修改 Panthera 类。
duration 是参考轨迹时间，限速或跟踪滞后时允许额外 settle_timeout 收敛。
该示例不进行碰撞检查；运行前确认原示例的初始位姿和路径适合现场。
"""

import time

import numpy as np
from scipy.spatial.transform import Rotation


def _array(value, shape, name):
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.all(np.isfinite(result)):
        raise ValueError(f"{name} 必须是形状为 {shape} 的有限数值数组")
    return result


def _rotation(value):
    matrix = _array(value, (3, 3), "rotation")
    if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6) or not np.isclose(
        np.linalg.det(matrix), 1.0, atol=1e-6
    ):
        raise ValueError("rotation 必须是合法旋转矩阵")
    return matrix.copy()


def moveL_velocity(robot, target_position, target_rotation=None, duration=2.0,
                   control_period=0.01, kp_position=4.0, kp_rotation=4.0,
                   damping=0.02, max_joint_velocity=0.5,
                   position_tolerance=0.002, rotation_tolerance=0.02,
                   settle_timeout=3.0, max_position_error=0.05):
    """阻塞执行单段直线，成功返回 True；跟踪失败返回 False。

    五次时间插值保证参考速度、加速度在两端为零。姿态沿最短旋转
    插值；target_rotation=None 保持起始姿态。阻尼最小二乘求解
    q_dot = J.T @ solve(J @ J.T + damping**2 * I, twist)。
    twist = 参考速度 + Kp * 位姿误差，使用 LOCAL_WORLD_ALIGNED 雅可比。
    max_joint_velocity 可为标量或各关节限速数组，并与配置限速取最小值。
    正常结束、失败及 Ctrl+C 均在 finally 中发送零速度。
    """
    try:
        for name, value in {
            "duration": duration, "control_period": control_period,
            "kp_position": kp_position, "kp_rotation": kp_rotation,
            "damping": damping, "position_tolerance": position_tolerance,
            "rotation_tolerance": rotation_tolerance,
            "settle_timeout": settle_timeout, "max_position_error": max_position_error,
        }.items():
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"{name} 必须是有限正数")
        target = _array(target_position, (3,), "target_position").copy()
        count = robot.motor_count
        limits = np.broadcast_to(np.asarray(max_joint_velocity, dtype=float), (count,)).copy()
        configured_limits = getattr(robot, "velocity_limits", None)
        if configured_limits is not None:
            limits = np.minimum(limits, _array(configured_limits, (count,), "velocity_limits"))
        if not np.all(np.isfinite(limits)) or np.any(limits <= 0):
            raise ValueError("关节速度上限必须为有限正数")

        q = _array(robot.get_current_pos(), (count,), "joint_positions")
        fk = robot.forward_kinematics(q)
        if fk is None:
            raise RuntimeError("未加载运动学模型")
        start_position = _array(fk['position'], (3,), "start_position").copy()
        start_rotation = _rotation(fk['rotation'])
        end_rotation = start_rotation if target_rotation is None else _rotation(target_rotation)
        displacement = target - start_position
        # 左乘旋转误差和角速度均用世界坐标表达，与雅可比坐标系一致。
        rotation_vector = Rotation.from_matrix(end_rotation @ start_rotation.T).as_rotvec()
        started = time.monotonic()
        next_tick = started
        previous_tick = started
        stable_cycles = 0

        while True:
            now = time.monotonic()
            elapsed = now - started
            if now - previous_tick > max(0.2, 5 * control_period):
                print("moveL 失败：控制循环延迟过大")
                return False
            previous_tick = now
            q = _array(robot.get_current_pos(), (count,), "joint_positions")
            fk = robot.forward_kinematics(q)
            position = _array(fk['position'], (3,), "position")
            rotation = _rotation(fk['rotation'])
            u = min(elapsed / duration, 1.0)
            s = 10*u**3 - 15*u**4 + 6*u**5
            s_dot = (30*u**2 - 60*u**3 + 30*u**4) / duration
            desired_position = start_position + s * displacement
            desired_rotation = Rotation.from_rotvec(s * rotation_vector).as_matrix() @ start_rotation
            position_error = desired_position - position
            rotation_error = Rotation.from_matrix(desired_rotation @ rotation.T).as_rotvec()

            if np.linalg.norm(position_error) > max_position_error:
                print("moveL 失败：位置跟踪误差超过上限")
                return False
            reached = (elapsed >= duration
                       and np.linalg.norm(target - position) <= position_tolerance
                       and np.linalg.norm(rotation_error) <= rotation_tolerance)
            stable_cycles = stable_cycles + 1 if reached else 0
            if stable_cycles >= 5:
                print(f"moveL 完成：耗时 {elapsed:.2f}s，位置误差 "
                      f"{np.linalg.norm(target - position)*1000:.2f}mm")
                return True
            if elapsed >= duration + settle_timeout:
                print("moveL 失败：到达目标超时（检查可达性、限速和阻尼参数）")
                return False

            twist = np.concatenate((s_dot * displacement + kp_position * position_error,
                                    s_dot * rotation_vector + kp_rotation * rotation_error))
            jacobian = _array(robot.get_jacobian(q), (6, count), "jacobian")
            velocity = jacobian.T @ np.linalg.solve(
                jacobian @ jacobian.T + damping**2 * np.eye(6), twist)
            velocity = _array(velocity, (count,), "joint_velocity")
            # 整体缩放保持关节速度比例，避免逐关节截断改变末端运动方向。
            velocity /= max(1.0, float(np.max(np.abs(velocity) / limits)))

            joint_limits = getattr(robot, "joint_limits", None)
            if joint_limits is not None:
                lower = _array(joint_limits['lower'], (count,), "lower") + 0.02
                upper = _array(joint_limits['upper'], (count,), "upper") - 0.02
                predicted = q + velocity * max(0.05, 2 * control_period)
                if np.any((velocity > 0) & (predicted >= upper)) or np.any(
                    (velocity < 0) & (predicted <= lower)
                ):
                    print("moveL 失败：接近关节限位")
                    return False
            if not robot.Joint_Vel(velocity.tolist()):
                print("moveL 失败：关节速度指令发送失败")
                return False
            next_tick += control_period
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()  # 不补发积压的控制指令
    finally:
        if not robot.Joint_Vel([0.0] * robot.motor_count):
            raise RuntimeError("零速度指令发送失败")


def main():
    # 延迟导入，便于在无硬件环境中独立测试控制算法。
    from Panthera_lib import Panthera

    robot = Panthera()
    try:
        if robot.model is None:
            raise RuntimeError("未加载运动学模型")
        print("关节速度模式 moveL 示例；初始化沿用位置控制示例")
        zero = [0.0] * robot.motor_count
        if not robot.Joint_Pos_Vel(zero, [0.5] * robot.motor_count, iswait=True):
            raise RuntimeError("回零失败")
        initial_rotation = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])
        initial_q = robot.inverse_kinematics([0.24, 0.0, 0.1], initial_rotation,
                                           robot.get_current_pos())
        if initial_q is None or not robot.moveJ(initial_q, duration=3.0, iswait=True):
            raise RuntimeError("移动到初始位姿失败")

        # 与位置控制示例相同的三段平移；时间放慢，便于观察速度闭环。
        for offset, duration in [([0.1, 0, 0], 4.0), ([0, 0.08, 0], 3.0),
                                 ([-0.04, -0.04, 0.04], 3.0)]:
            fk = robot.forward_kinematics()
            if not moveL_velocity(robot, np.asarray(fk['position']) + offset,
                                  fk['rotation'], duration=duration):
                return
            time.sleep(0.5)

        # 正方形逐段执行，每个角点停稳；不进行拐角连续过渡。
        fk = robot.forward_kinematics()
        start = np.asarray(fk['position'])
        for offset in [[-0.07, 0, 0], [-0.07, -0.07, 0], [0, -0.07, 0], [0, 0, 0]]:
            if not moveL_velocity(robot, start + offset, fk['rotation'], duration=3.0):
                return
        print("全部轨迹完成")
    finally:
        if not robot.Joint_Vel([0.0] * robot.motor_count):
            raise RuntimeError("零速度指令发送失败")


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\n程序被用户中断，已尝试发送零速度")
