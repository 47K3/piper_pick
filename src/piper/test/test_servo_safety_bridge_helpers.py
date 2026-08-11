"""Tests for PiPER Servo command validation helpers."""

import pytest

from piper_msgs.msg import PiperStatusMsg
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from piper.servo_safety_bridge import clamp_to_joint_limits
from piper.servo_safety_bridge import ordered_servo_positions
from piper.servo_safety_bridge import piper_status_is_safe


ARM_NAMES = [f'joint{index}' for index in range(1, 7)]


def test_limit_noise_is_clamped_but_real_violation_is_rejected():
    result = clamp_to_joint_limits(
        ARM_NAMES,
        [0.0, -0.006, 0.005, 0.0, 0.0, 0.0],
        accepted_margin=0.01,
    )
    assert result == pytest.approx([0.0] * 6)
    assert clamp_to_joint_limits(
        ARM_NAMES,
        [0.0, -0.02, 0.0, 0.0, 0.0, 0.0],
        accepted_margin=0.01,
    ) is None


def test_servo_trajectory_is_reordered_to_piper_joint_order():
    trajectory = JointTrajectory()
    trajectory.joint_names = list(reversed(ARM_NAMES))
    point = JointTrajectoryPoint()
    point.positions = [-0.6, 0.5, -0.4, -0.3, 0.2, 0.1]
    trajectory.points = [point]
    assert ordered_servo_positions(trajectory, 0.01) == pytest.approx(
        [0.1, 0.2, -0.3, -0.4, 0.5, -0.6]
    )


def test_servo_trajectory_rejects_missing_or_duplicate_joints():
    trajectory = JointTrajectory()
    trajectory.joint_names = ARM_NAMES[:-1]
    point = JointTrajectoryPoint()
    point.positions = [0.0] * 5
    trajectory.points = [point]
    assert ordered_servo_positions(trajectory, 0.01) is None


def test_piper_status_requires_no_teaching_fault_or_limit_flags():
    status = PiperStatusMsg()
    status.ctrl_mode = 1
    status.teach_status = 2
    status.arm_status = 0
    status.err_code = 0
    assert piper_status_is_safe(status)
    status.teach_status = 1
    assert not piper_status_is_safe(status)
    status.teach_status = 2
    status.joint_4_angle_limit = True
    assert not piper_status_is_safe(status)
