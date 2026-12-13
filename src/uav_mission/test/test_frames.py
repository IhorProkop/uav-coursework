import math

import numpy as np
import pytest

from uav_mission.core.frames import (
    IDENTITY_QUATERNION,
    RigidTransform,
    frame_alignment,
    quaternion_from_yaw,
    rotation_matrix,
    yaw_from_quaternion,
)

ROLL_HALF_TURN = (1.0, 0.0, 0.0, 0.0)


@pytest.mark.parametrize("yaw", [0.0, 0.3, math.pi / 2.0, -2.5, 3.0])
def test_yaw_survives_quaternion_round_trip(yaw):
    assert yaw_from_quaternion(quaternion_from_yaw(yaw)) == pytest.approx(yaw)


def test_identity_quaternion_gives_identity_matrix():
    assert np.allclose(rotation_matrix(IDENTITY_QUATERNION), np.eye(3))


def test_yaw_rotation_turns_x_axis_towards_y_axis():
    rotation = rotation_matrix(quaternion_from_yaw(math.pi / 2.0))
    assert np.allclose(rotation @ np.array([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0])


def test_quaternion_is_normalised_before_use():
    scaled = tuple(4.0 * value for value in quaternion_from_yaw(0.7))
    assert np.allclose(rotation_matrix(scaled), rotation_matrix(quaternion_from_yaw(0.7)))


def test_zero_quaternion_is_rejected():
    with pytest.raises(ValueError):
        rotation_matrix((0.0, 0.0, 0.0, 0.0))


def test_identity_transform_keeps_point():
    assert RigidTransform.identity().apply_to_point((1.0, -2.0, 3.0)) == (1.0, -2.0, 3.0)


def test_transform_rotates_then_translates_point():
    transform = RigidTransform.from_pose((1.0, 2.0, 0.0), quaternion_from_yaw(math.pi / 2.0))
    assert transform.apply_to_point((1.0, 0.0, 0.0)) == pytest.approx((1.0, 3.0, 0.0))


def test_vector_rotation_ignores_translation():
    transform = RigidTransform.from_pose((5.0, 5.0, 5.0), quaternion_from_yaw(math.pi))
    assert transform.rotate_vector((1.0, 0.0, 0.0)) == pytest.approx((-1.0, 0.0, 0.0))


def test_inverse_undoes_transform():
    transform = RigidTransform.from_pose((1.0, -3.0, 2.0), quaternion_from_yaw(0.8))
    point = (0.4, 2.2, -1.0)
    restored = transform.inverse().apply_to_point(transform.apply_to_point(point))
    assert restored == pytest.approx(point)


def test_composition_applies_right_transform_first():
    shift = RigidTransform.from_pose((1.0, 0.0, 0.0), IDENTITY_QUATERNION)
    turn = RigidTransform.from_pose((0.0, 0.0, 0.0), quaternion_from_yaw(math.pi / 2.0))
    assert turn.compose(shift).apply_to_point((0.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0))
    assert shift.compose(turn).apply_to_point((0.0, 0.0, 0.0)) == pytest.approx((1.0, 0.0, 0.0))


def test_alignment_maps_source_frame_coordinates_to_target_frame():
    body_in_map = RigidTransform.from_pose((2.0, 1.0, 0.0), quaternion_from_yaw(math.pi / 2.0))
    body_in_odometry = RigidTransform.from_pose((5.0, 5.0, 0.0), quaternion_from_yaw(0.0))
    alignment = frame_alignment(body_in_map, body_in_odometry)
    assert alignment.apply_to_point((5.0, 5.0, 0.0)) == pytest.approx((2.0, 1.0, 0.0))
    assert alignment.apply_to_point((6.0, 5.0, 0.0)) == pytest.approx((2.0, 2.0, 0.0))
    assert alignment.rotate_vector((1.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0))


def test_alignment_of_identical_frames_is_identity():
    pose = RigidTransform.from_pose((3.0, -1.0, 2.0), quaternion_from_yaw(1.1))
    alignment = frame_alignment(pose, pose)
    assert alignment.apply_to_point((0.5, 0.6, 0.7)) == pytest.approx((0.5, 0.6, 0.7))


def test_alignment_handles_frame_with_inverted_vertical_axis():
    body_in_flipped = RigidTransform.from_pose((0.0, 0.0, 0.0), ROLL_HALF_TURN)
    body_in_upright = RigidTransform.from_pose((0.0, 0.0, 0.0), IDENTITY_QUATERNION)
    alignment = frame_alignment(body_in_upright, body_in_flipped)
    assert alignment.rotate_vector((1.0, 0.0, 0.0)) == pytest.approx((1.0, 0.0, 0.0))
    assert alignment.rotate_vector((0.0, 1.0, 0.0)) == pytest.approx((0.0, -1.0, 0.0))
    assert alignment.rotate_vector((0.0, 0.0, 1.0)) == pytest.approx((0.0, 0.0, -1.0))
