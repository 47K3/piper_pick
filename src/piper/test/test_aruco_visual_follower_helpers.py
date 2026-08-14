"""Tests for deterministic ArUco follower filtering and control helpers."""

import pytest

from piper.aruco_visual_follower import compute_camera_velocity
from piper.aruco_visual_follower import deadband_error
from piper.aruco_visual_follower import EmaVectorFilter
from piper.aruco_visual_follower import FollowerConfig
from piper.aruco_visual_follower import rotate_vector_by_quaternion


def test_deadband_removes_noise_without_output_jump():
    assert deadband_error(0.010, 0.012) == 0.0
    assert deadband_error(-0.012, 0.012) == 0.0
    assert deadband_error(0.015, 0.012) == pytest.approx(0.003)
    assert deadband_error(-0.015, 0.012) == pytest.approx(-0.003)


def test_camera_velocity_centres_marker_and_holds_distance():
    config = FollowerConfig()
    error, velocity = compute_camera_velocity(
        (0.010, -0.010, 0.305), config
    )
    assert error == pytest.approx((0.010, -0.010, 0.005))
    assert velocity == (0.0, 0.0, 0.0)


def test_camera_velocity_is_bounded_in_physical_units():
    config = FollowerConfig(
        desired_distance=0.30,
        proportional_gain=0.5,
        deadband=0.01,
        max_linear_speed=0.01,
    )
    _, velocity = compute_camera_velocity((0.20, -0.20, 0.50), config)
    component = 0.01 / (3.0 ** 0.5)
    assert velocity == pytest.approx((component, -component, component))
    assert sum(value ** 2 for value in velocity) ** 0.5 <= 0.01


def test_vector_rotation_preserves_speed_and_direction():
    half_root = 2.0 ** -0.5
    rotated = rotate_vector_by_quaternion(
        (1.0, 0.0, 0.0),
        (0.0, 0.0, half_root, half_root),
    )
    assert rotated == pytest.approx((0.0, 1.0, 0.0), abs=1.0e-9)
    assert sum(value ** 2 for value in rotated) ** 0.5 == pytest.approx(1.0)


def test_vector_rotation_rejects_zero_quaternion():
    with pytest.raises(ValueError):
        rotate_vector_by_quaternion(
            (1.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 0.0),
        )


def test_ema_filter_rejects_bad_alpha_and_smooths_samples():
    with pytest.raises(ValueError):
        EmaVectorFilter(0.0)
    filter_ = EmaVectorFilter(0.25)
    assert filter_.update((0.0, 0.0, 0.30)) == (0.0, 0.0, 0.30)
    assert filter_.update((0.04, 0.0, 0.34)) == pytest.approx(
        (0.01, 0.0, 0.31)
    )
    filter_.reset()
    assert filter_.value is None
