"""Unit tests for the real-trajectory bridge's pure safety helpers."""

import math

import pytest

from piper.real_trajectory_bridge import interpolate_positions
from piper.real_trajectory_bridge import max_abs_error
from piper.real_trajectory_bridge import positions_within_limits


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
    assert not positions_within_limits(['joint7'], [0.05])
