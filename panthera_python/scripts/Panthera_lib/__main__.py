"""Installed SDK tools; doctor and init-config never connect to hardware."""
import argparse
import os
from pathlib import Path
import shutil
import sys
import time

import numpy as np
import pinocchio as pin
import yaml


def resources():
    packaged = Path(__file__).parent / '_resources'
    return packaged if packaged.is_dir() else Path(__file__).resolve().parents[2]


def doctor():
    import hightorque_robot
    import scipy
    import osqp
    print(f'Python: {sys.version.split()[0]} ({sys.executable})')
    print(f'SDK: {hightorque_robot.__file__}')
    print(f'NumPy {np.__version__}; Pinocchio {pin.__version__}; '
          f'SciPy {scipy.__version__}; OSQP {osqp.__version__}')
    for role in ('Follower', 'Leader'):
        config_file = resources() / 'robot_param' / f'{role}.yaml'
        config = yaml.safe_load(config_file.read_text(encoding='utf-8-sig'))
        motor_file = (config_file.parent / config['robot']['param_file']).resolve()
        if not motor_file.is_file():
            raise FileNotFoundError(motor_file)
        model = pin.buildModelFromUrdf(str(config_file.parent / config['urdf']['file_path']))
        for name in config['kinematics']['joint_names']:
            if not model.existJointName(name):
                raise ValueError(f'Missing joint: {name}')
        print(f'{role}: configuration and URDF OK ({model.nq} DOF)')
    print('PASS: environment ready; no hardware connection was opened.')


def init_config(args):
    destination = args.output.resolve()
    if destination.exists():
        raise FileExistsError(f'配置目录已存在，不会覆盖: {destination}')
    # Preserve the original relative paths, including the model directory name.
    source = resources()
    destination.mkdir(parents=True)
    shutil.copytree(source / 'robot_param', destination / 'robot_param')
    model_dir = 'Panthera-HT_description_V1.1.0'
    shutil.copytree(source / model_dir / 'urdf', destination / model_dir / 'urdf')
    for motor_file in (destination / 'robot_param' / 'motor_param').glob('*.yaml'):
        config = yaml.safe_load(motor_file.read_text(encoding='utf-8-sig'))
        config['robot']['Serial_Type'] = 'COM'
        config['robot']['Serial_Ports'] = [args.port.upper()]
        motor_file.write_text(yaml.safe_dump(config, allow_unicode=True, sort_keys=False), encoding='utf-8')
    for role in ('Follower', 'Leader'):
        path = destination / 'robot_param' / f'{role}.yaml'
        config = yaml.safe_load(path.read_text(encoding='utf-8-sig'))
        config['robot']['gripper_installed'] = args.gripper == 'yes'
        path.write_text(yaml.safe_dump(config, allow_unicode=True, sort_keys=False), encoding='utf-8')
    print(f'配置已创建: {destination / "robot_param" / "Follower.yaml"}')


def read_state(args):
    from . import Panthera
    if not args.config.is_file():
        raise FileNotFoundError(args.config)
    robot = Panthera(config_path=str(args.config.resolve()))
    iteration = 0
    try:
        while args.count == 0 or iteration < args.count:
            start = time.perf_counter()
            robot.send_get_motor_state_cmd()
            time.sleep(0.02)
            rows = [f'\n{time.strftime("%H:%M:%S")} 机械臂状态']
            for index, state in enumerate(robot.get_current_state(), 1):
                rows.append(f'关节{index}: 位置={state.position:.3f} rad, '
                            f'速度={state.velocity:.3f} rad/s, 力矩={state.torque:.3f}, '
                            f'模式={state.mode}, 故障码=0x{state.fault:02X}')
            if robot.has_gripper:
                state = robot.get_current_state_gripper()
                rows.append(f'夹爪: 位置={state.position:.3f} rad, '
                            f'模式={state.mode}, 故障码=0x{state.fault:02X}')
            print('\n'.join(rows), flush=True)
            iteration += 1
            if args.count == 0 or iteration < args.count:
                time.sleep(max(0.0, args.interval - (time.perf_counter() - start)))
    except KeyboardInterrupt:
        print('\n读取已停止。')


def com_port(value):
    import re
    if not re.fullmatch(r'COM[1-9][0-9]*', value.upper()):
        raise argparse.ArgumentTypeError('请填写 COM5 这样的 Windows 串口名。')
    return value.upper()


def main():
    parser = argparse.ArgumentParser(description='Panthera Windows Python SDK')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('doctor', help='离线检查依赖、DLL 和 URDF')
    config = commands.add_parser('init-config', help='导出可编辑配置（不覆盖已有目录）')
    config.add_argument('--output', type=Path, required=True)
    config.add_argument('--port', type=com_port, required=True)
    config.add_argument('--gripper', choices=('yes', 'no'), default='yes')
    state = commands.add_parser('read-state', help='连接机械臂并读取状态')
    state.add_argument('--config', type=Path, required=True)
    state.add_argument('--interval', type=float, default=0.5)
    state.add_argument('--count', type=int, default=0, help='0 为持续读取')
    args = parser.parse_args()
    if args.command == 'read-state' and (not np.isfinite(args.interval) or args.interval < 0.02 or args.count < 0):
        parser.error('interval 必须是至少 0.02 秒的有限数值，count 必须非负')
    try:
        {'doctor': lambda: doctor(), 'init-config': lambda: init_config(args),
         'read-state': lambda: read_state(args)}[args.command]()
    except (OSError, ValueError, RuntimeError) as error:
        print(f'ERROR: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
