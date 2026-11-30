#!/usr/bin/env python3
"""固定末端姿态的逆解运动：归零 → 两个目标 → 返回零位。"""
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace, MethodType

import numpy as np
import yaml
from Panthera_lib import Panthera

TARGETS = ([0.20, 0.0, 0.10], [0.20, 0.0, 0.15])
ROTATION = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])


def preflight(config_path=None):
    """只加载模型，全部目标逆解成功后才允许连接硬件。"""
    config_path = Path(config_path or os.environ.get('PANTHERA_CONFIG') or
                       Path(__file__).resolve().parents[1] / 'robot_param/Follower.yaml').resolve()
    config = yaml.safe_load(config_path.read_text(encoding='utf-8-sig'))
    model = SimpleNamespace(config=config, config_dir=str(config_path.parent),
                            gripper_installed=config['robot'].get('gripper_installed', True),
                            joint_ids=[], motor_count=len(config['kinematics']['joint_names']),
                            joint_limits={k: np.asarray(v) for k, v in config['robot']['joint_limits'].items()})
    for name in ('_create_urdf_without_gripper', '_load_urdf_model',
                 '_inverse_kinematics_dls_single_impl', 'forward_kinematics'):
        setattr(model, name, MethodType(getattr(Panthera, name), model))
    model._load_urdf_model()
    seed = np.zeros(model.motor_count)
    solutions = []
    for i, target in enumerate(TARGETS, 1):
        print(f'预检目标 {i}: {target} m，固定姿态 Ry(90°)')
        q = model._inverse_kinematics_dls_single_impl(target, ROTATION, seed, 1000, 1e-4, 1e-2, True)
        if q is None:
            raise RuntimeError(f'目标 {i} 逆解失败，未连接硬件、未发送运动指令')
        print(f'  关节目标 (rad): {np.round(q, 4).tolist()}')
        solutions.append(q)
        seed = q
    return str(config_path), solutions


def move(robot, target, label):
    print(f'\n{label}，目标 (rad): {np.round(target, 4).tolist()}，请求时长 3 s')
    # 使用 YAML 中的力矩上限，不再固定为每关节 10 N·m。
    if not robot.moveJ(target, duration=3.0, max_tqu=robot.max_torque, iswait=True):
        errors = np.abs(robot.get_current_pos() - target)
        details = ', '.join(f'J{i+1}={e:.4f}' for i, e in enumerate(errors))
        raise RuntimeError(f'{label}失败或超时；关节误差 (rad): {details}')
    print('  反馈到位：所有关节误差 <= 0.1 rad')


def main():
    config, solutions = preflight()
    if '--simulate' in sys.argv:
        print('PASS: 两个目标逆解预检通过，未连接硬件')
        return
    robot = Panthera(config)
    zero = np.zeros(robot.motor_count)
    move(robot, zero, '初始归零')
    for i, q in enumerate(solutions, 1):
        move(robot, q, f'执行目标 {i}')
        print('保持位置 3 s')
        time.sleep(3)
    move(robot, zero, '返回零位')
    print('保持零位 2 s；程序退出后电机停止，请支撑机械臂')
    time.sleep(2)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('程序被中断')
    except Exception as error:
        print(f'示例失败: {error}')
        raise SystemExit(1)
