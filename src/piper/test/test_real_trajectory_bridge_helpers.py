"""Unit tests for the real-trajectory bridge's pure safety helpers."""

from contextlib import nullcontext
import math

import pytest

from rclpy.action import GoalResponse

from piper.real_trajectory_bridge import RealTrajectoryBridge
from piper.real_trajectory_bridge import gripper_settle_tolerance
from piper.real_trajectory_bridge import interpolate_positions
from piper.real_trajectory_bridge import max_abs_error
from piper.real_trajectory_bridge import monotonic_gripper_path
from piper.real_trajectory_bridge import positions_within_limits
from piper.real_trajectory_bridge import speed_within_limit


def test_interpolation_is_bounded():
    assert interpolate_positions([0.0, 1.0], [1.0, 3.0], 0.25) == [
        0.25,
        1.5,
    ]
    assert interpolate_positions([0.0], [1.0], -1.0) == [0.0]
    assert interpolate_positions([0.0], [1.0], 2.0) == [1.0]


def test_max_error_rejects_mismatched_or_empty_vectors():
    assert math.isinf(max_abs_error([], []))
    assert math.isinf(max_abs_error([0.0], [0.0, 1.0]))
    assert max_abs_error([0.0, 2.0], [0.1, 1.7]) == pytest.approx(0.3)


def test_joint_limits_reject_unknown_nonfinite_and_out_of_range_values():
    assert positions_within_limits(['joint1', 'joint2'], [0.0, 0.2])
    assert not positions_within_limits(['unknown'], [0.0])
    assert not positions_within_limits(['joint1'], [math.nan])
    assert not positions_within_limits(['joint2'], [-0.01])
    assert positions_within_limits(['joint2'], [-0.01], margin=0.05)
    assert positions_within_limits(['joint7'], [0.04])
    assert not positions_within_limits(['joint7'], [0.05])


def test_speed_limit_allows_only_float_roundoff_at_boundary():
    assert speed_within_limit(0.35, 0.35)
    assert speed_within_limit(0.3500000001, 0.35)
    assert not speed_within_limit(0.350001, 0.35)
    assert not speed_within_limit(math.nan, 0.35)


def test_only_max_open_gripper_target_uses_saturation_tolerance():
    assert gripper_settle_tolerance(0.020, 0.004, 0.007) == 0.004
    assert gripper_settle_tolerance(0.0389, 0.004, 0.007) == 0.004
    assert gripper_settle_tolerance(0.039, 0.004, 0.007) == 0.007
    assert gripper_settle_tolerance(0.039916, 0.004, 0.007) == 0.007
    assert gripper_settle_tolerance(0.040, 0.004, 0.007) == 0.007


def test_gripper_path_must_reach_target_without_overshoot_or_reversal():
    assert monotonic_gripper_path(0.005, [0.005, 0.015, 0.030])
    assert monotonic_gripper_path(0.030, [0.025, 0.010, 0.005])
    assert not monotonic_gripper_path(0.005, [0.020, 0.040, 0.030])
    assert not monotonic_gripper_path(0.030, [0.020, 0.025, 0.005])


class _SingleArgumentLogger:
    def __init__(self):
        self.errors = []
        self.warnings = []

    def error(self, message):
        self.errors.append(message)

    def warning(self, message):
        self.warnings.append(message)


class _GoalCallbackHarness:
    def __init__(self, valid, reason='ok', can_execute=True):
        self._state_lock = nullcontext()
        self._active_group = None
        self._gripper_hold_enabled = False
        self._valid = valid
        self._reason = reason
        self._can_execute = can_execute
        self.logger = _SingleArgumentLogger()

    def _validate_trajectory(self, _trajectory, _expected_names, _group):
        return self._valid, self._reason

    def _can_execute_locked(self):
        return self._can_execute

    def get_logger(self):
        return self.logger


def test_goal_callback_logs_accepted_trajectory_without_crashing():
    bridge = _GoalCallbackHarness(valid=True)
    request = type('Request', (), {'trajectory': object()})()

    response = RealTrajectoryBridge._goal_callback(
        bridge, request, 'gripper'
    )

    assert response == GoalResponse.ACCEPT
    assert bridge._active_group == 'gripper'
    assert bridge.logger.warnings == [
        'Accepted physical gripper trajectory.'
    ]


def test_goal_callback_logs_rejected_trajectory_without_crashing():
    bridge = _GoalCallbackHarness(valid=True, can_execute=False)
    request = type('Request', (), {'trajectory': object()})()

    response = RealTrajectoryBridge._goal_callback(
        bridge, request, 'gripper'
    )

    assert response == GoalResponse.REJECT
    assert bridge.logger.errors == [
        'Rejected gripper goal: Bridge is locked or feedback/status is unsafe.'
    ]


def test_goal_callback_atomically_clears_latched_gripper_hold():
    bridge = _GoalCallbackHarness(valid=True)
    bridge._gripper_hold_enabled = True
    request = type('Request', (), {'trajectory': object()})()

    response = RealTrajectoryBridge._goal_callback(
        bridge, request, 'gripper'
    )

    assert response == GoalResponse.ACCEPT
    assert bridge._active_group == 'gripper'
    assert bridge._gripper_hold_enabled is False
    assert bridge.logger.warnings == [
        'Accepted physical gripper trajectory with atomic handoff from the '
        'latched grasp hold.'
    ]
