"""Unit tests for safe-disable pose validation."""

import math

from piper.safe_disable_node import finite_joint_positions
from piper.safe_disable_node import in_safe_envelope
from piper.safe_disable_node import valid_joint_target


def _pose():
    return {
        'joint1': 0.02,
        'joint2': 0.10,
        'joint3': -0.10,
        'joint4': -0.02,
        'joint5': 0.35,
        'joint6': 0.63,
    }


def test_current_parking_pose_is_in_safe_envelope():
    """Accept the parking target used for the current hardware setup."""
    assert in_safe_envelope(_pose())


def test_envelope_rejects_wrong_joint_signs():
    """Reject positions beyond the J2/J3 folded-direction limits."""
    pose = _pose()
    pose['joint2'] = -0.01
    assert not in_safe_envelope(pose)
    pose = _pose()
    pose['joint3'] = 0.01
    assert not in_safe_envelope(pose)


def test_target_limits_are_checked():
    """Reject a commanded target outside the SDK joint limits."""
    assert valid_joint_target(_pose())
    pose = _pose()
    pose['joint5'] = 2.0
    assert not valid_joint_target(pose)


def test_non_finite_feedback_is_rejected():
    """Reject NaN feedback before it can enter the state machine."""
    pose = _pose()
    pose['joint4'] = math.nan
    assert not finite_joint_positions(pose)
