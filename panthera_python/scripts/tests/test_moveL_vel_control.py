"""离线控制回归：不导入 Panthera、不连接硬件。"""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation


spec = importlib.util.spec_from_file_location(
    'move_l_velocity', Path(__file__).resolve().parents[1] / '6_moveL_vel_control.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class FakeRobot:
    motor_count = 6
    velocity_limits = np.full(6, 0.3)
    joint_limits = None

    def __init__(self, frozen=False):
        self.q = np.zeros(6)
        self.velocity = np.zeros(6)
        self.commands = []
        self.positions = []
        self.clock = 0.0
        self.frozen = frozen

    def sleep(self, dt):
        if not self.frozen:
            self.q += self.velocity * dt
        self.clock += dt
        self.positions.append(self.q[:3].copy())

    def get_current_pos(self):
        return self.q.copy()

    def forward_kinematics(self, q):
        return {'position': q[:3], 'rotation': Rotation.from_rotvec(q[3:]).as_matrix()}

    def get_jacobian(self, q):
        # 笛卡尔虚拟关节；测试旋转只绕 Z 轴，角速度映射为单位阵。
        return np.eye(6)

    def Joint_Vel(self, velocity):
        self.velocity = np.asarray(velocity)
        self.commands.append(self.velocity.copy())
        return True


class MoveLVelocityTest(unittest.TestCase):
    def run_motion(self, robot, target, **kwargs):
        with patch.object(module.time, 'monotonic', side_effect=lambda: robot.clock), \
                patch.object(module.time, 'sleep', side_effect=robot.sleep):
            return module.moveL_velocity(robot, target, **kwargs)

    def assert_stopped(self, robot):
        np.testing.assert_array_equal(robot.commands[-1], np.zeros(6))

    def test_line_and_rotation(self):
        robot = FakeRobot()
        target = np.array([0.05, -0.03, 0.02])
        rotation = Rotation.from_rotvec([0, 0, 0.15]).as_matrix()
        self.assertTrue(self.run_motion(robot, target, target_rotation=rotation))
        self.assertLess(np.linalg.norm(robot.q[:3] - target), 0.002)
        self.assertLess(abs(robot.q[5] - 0.15), 0.02)
        self.assertLess(np.max(np.linalg.norm(np.cross(robot.positions, target), axis=1)), 1e-10)
        self.assert_stopped(robot)

    def test_saturation_and_timeout(self):
        robot = FakeRobot(frozen=True)
        self.assertFalse(self.run_motion(robot, [0.04, 0, 0], duration=0.1,
                                         settle_timeout=0.2, max_joint_velocity=0.1))
        self.assertLessEqual(np.max(np.abs(robot.commands)), 0.1 + 1e-12)
        self.assert_stopped(robot)

    def test_joint_limit(self):
        robot = FakeRobot()
        robot.joint_limits = {'lower': np.full(6, -1.), 'upper': np.full(6, 0.025)}
        self.assertFalse(self.run_motion(robot, [0.04, 0, 0]))
        self.assertLess(robot.q[0], 0.005)
        self.assert_stopped(robot)

    def test_interrupt_stops(self):
        robot = FakeRobot()
        with patch.object(robot, 'get_jacobian', side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                self.run_motion(robot, [0.04, 0, 0])
        self.assert_stopped(robot)

    def test_invalid_input_stops(self):
        robot = FakeRobot()
        with self.assertRaises(ValueError):
            self.run_motion(robot, [float('nan'), 0, 0])
        self.assert_stopped(robot)

    def test_tracking_error_stops(self):
        robot = FakeRobot(frozen=True)
        self.assertFalse(self.run_motion(robot, [0.1, 0, 0]))
        self.assert_stopped(robot)


if __name__ == '__main__':
    unittest.main()
