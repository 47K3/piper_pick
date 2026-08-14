"""Tests for calibrated camera and table collision geometry helpers."""

import math

import pytest

from piper.camera_collision_model import make_pose
from piper.camera_collision_model import make_table_slabs


def test_pose_normalizes_calibration_quaternion():
    pose = make_pose((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 2.0))
    assert pose.orientation.w == 1.0
    assert math.isclose(pose.position.z, 3.0)


def test_table_is_split_around_robot_base_cutout():
    slabs = make_table_slabs(
        0.10, -0.05, 1.20, 1.10, 0.24, 0.05, 0.16, 0.005
    )
    assert {slab.id for slab in slabs} == {
        'servo_table_left',
        'servo_table_right',
        'servo_table_rear',
        'servo_table_front',
    }
    assert all(slab.header.frame_id == 'base_link' for slab in slabs)
    assert all(
        dimension > 0.0
        for slab in slabs
        for dimension in slab.primitives[0].dimensions
    )


def test_table_rejects_cutout_outside_surface():
    with pytest.raises(ValueError):
        make_table_slabs(
            0.0, 0.0, 0.20, 0.20, 0.0, 0.05, 0.16, 0.005
        )
