import math

import pytest

from uav_mission.core.path_tracking import PathTracker
from uav_mission.core.velocity import (
    SpeedProfile,
    limit_velocity_change,
    speed_of,
    velocity_towards,
)

PROFILE = SpeedProfile(max_speed=0.6, min_speed=0.1, approach_gain=0.8)
CORNER_PATH = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0)]


def test_speed_is_limited_far_from_target():
    assert PROFILE.speed_for_distance(5.0) == 0.6


def test_speed_decreases_proportionally_near_target():
    assert PROFILE.speed_for_distance(0.5) == pytest.approx(0.4)


def test_speed_never_drops_below_minimum_while_moving():
    assert PROFILE.speed_for_distance(0.01) == 0.1


def test_speed_is_zero_at_target():
    assert PROFILE.speed_for_distance(0.0) == 0.0
    assert PROFILE.speed_for_distance(-0.1) == 0.0


def test_speed_never_exceeds_limit_for_any_distance():
    assert all(PROFILE.speed_for_distance(step * 0.05) <= 0.6 for step in range(400))


@pytest.mark.parametrize(
    "max_speed, min_speed, gain",
    [(0.0, 0.0, 1.0), (-0.5, 0.1, 1.0), (0.5, 0.6, 1.0), (0.5, -0.1, 1.0), (0.5, 0.1, 0.0)],
)
def test_invalid_speed_profile_is_rejected(max_speed, min_speed, gain):
    with pytest.raises(ValueError):
        SpeedProfile(max_speed, min_speed, gain)


def test_velocity_points_at_target_with_requested_speed():
    velocity = velocity_towards((1.0, 1.0), (4.0, 5.0), 0.5)
    assert velocity == pytest.approx((0.3, 0.4))
    assert speed_of(velocity) == pytest.approx(0.5)


def test_velocity_is_zero_when_already_at_target():
    assert velocity_towards((2.0, 2.0), (2.0, 2.0), 0.5) == (0.0, 0.0)


def test_velocity_is_zero_for_zero_speed():
    assert velocity_towards((0.0, 0.0), (1.0, 0.0), 0.0) == (0.0, 0.0)


def test_small_velocity_change_is_applied_fully():
    assert limit_velocity_change((0.0, 0.0), (0.05, 0.0), 1.0, 0.1) == (0.05, 0.0)


def test_large_velocity_change_is_limited_by_acceleration():
    limited = limit_velocity_change((0.0, 0.0), (0.6, 0.8), 1.0, 0.1)
    assert limited == pytest.approx((0.06, 0.08))


def test_velocity_change_limit_applies_to_braking():
    limited = limit_velocity_change((0.5, 0.0), (0.0, 0.0), 1.0, 0.1)
    assert limited == pytest.approx((0.4, 0.0))


@pytest.mark.parametrize("acceleration, time_step", [(0.0, 0.1), (1.0, 0.0)])
def test_disabled_acceleration_limit_returns_desired_velocity(acceleration, time_step):
    assert limit_velocity_change((0.0, 0.0), (1.0, 1.0), acceleration, time_step) == (1.0, 1.0)


def test_tracker_reports_path_length():
    tracker = PathTracker(CORNER_PATH, 0.5)
    assert tracker.total_length == pytest.approx(7.0)
    assert tracker.remaining_length == pytest.approx(7.0)
    assert tracker.points == CORNER_PATH


def test_tracker_projects_position_onto_path():
    tracker = PathTracker(CORNER_PATH, 0.5)
    tracker.update((1.0, 0.3))
    assert tracker.progress == pytest.approx(1.0)
    assert tracker.cross_track_error == pytest.approx(0.3)
    assert tracker.remaining_length == pytest.approx(6.0)
    assert tracker.current_segment == 0


def test_target_point_is_lookahead_distance_ahead():
    tracker = PathTracker(CORNER_PATH, 0.5)
    tracker.update((1.0, 0.0))
    assert tracker.target_point() == pytest.approx((1.5, 0.0))


def test_target_point_follows_corner():
    tracker = PathTracker(CORNER_PATH, 0.5)
    tracker.update((3.8, 0.0))
    assert tracker.target_point() == pytest.approx((4.0, 0.3))


def test_target_point_is_clamped_to_path_end():
    tracker = PathTracker(CORNER_PATH, 0.5)
    visited = [(1.0, 0.0), (2.0, 0.0), (3.0, 0.0), (4.0, 0.0), (4.0, 1.0), (4.0, 2.0), (4.0, 2.9)]
    for position in visited:
        tracker.update(position)
    assert tracker.target_point() == pytest.approx((4.0, 3.0))
    assert tracker.remaining_length == pytest.approx(0.1)


def test_segments_beyond_search_window_are_not_matched():
    tracker = PathTracker(CORNER_PATH, 0.5, search_window=1.0)
    tracker.update((4.0, 2.9))
    assert tracker.progress == pytest.approx(4.0)
    assert tracker.cross_track_error == pytest.approx(2.9)


def test_progress_never_moves_backwards():
    tracker = PathTracker(CORNER_PATH, 0.5)
    tracker.update((2.0, 0.0))
    tracker.update((1.0, 0.0))
    assert tracker.progress == pytest.approx(2.0)
    assert tracker.cross_track_error == pytest.approx(1.0)


def test_progress_moves_to_next_segment_after_corner():
    tracker = PathTracker(CORNER_PATH, 0.5)
    tracker.update((3.9, 0.0))
    tracker.update((4.1, 1.0))
    assert tracker.current_segment == 1
    assert tracker.progress == pytest.approx(5.0)


def test_far_part_of_path_is_not_matched_early():
    loop = [(0.0, 0.0), (5.0, 0.0), (5.0, 0.5), (0.0, 0.5)]
    tracker = PathTracker(loop, 0.3, search_window=1.0)
    tracker.update((1.0, 0.4))
    assert tracker.progress == pytest.approx(1.0)


def test_remaining_points_start_at_projection():
    tracker = PathTracker(CORNER_PATH, 0.5)
    tracker.update((2.0, 0.2))
    remaining = tracker.remaining_points()
    assert remaining[0] == pytest.approx((2.0, 0.0))
    assert remaining[1:] == [(4.0, 0.0), (4.0, 3.0)]


def test_point_at_handles_repeated_points():
    tracker = PathTracker([(0.0, 0.0), (0.0, 0.0), (2.0, 0.0)], 0.5)
    assert tracker.point_at(0.0) == (0.0, 0.0)
    assert tracker.point_at(1.0) == pytest.approx((1.0, 0.0))
    assert tracker.point_at(99.0) == pytest.approx((2.0, 0.0))


def test_point_at_end_of_path_with_repeated_last_point():
    tracker = PathTracker([(0.0, 0.0), (2.0, 0.0), (2.0, 0.0)], 0.5)
    assert tracker.point_at(2.0) == (2.0, 0.0)


def test_tracker_requires_two_points():
    with pytest.raises(ValueError):
        PathTracker([(0.0, 0.0)], 0.5)


@pytest.mark.parametrize("lookahead", [0.0, -0.2])
def test_tracker_requires_positive_lookahead(lookahead):
    with pytest.raises(ValueError):
        PathTracker(CORNER_PATH, lookahead)


def test_following_target_point_reaches_path_end():
    tracker = PathTracker(CORNER_PATH, 0.4)
    position = (0.0, 0.0)
    for _ in range(400):
        tracker.update(position)
        speed = PROFILE.speed_for_distance(tracker.remaining_length)
        velocity = velocity_towards(position, tracker.target_point(), speed)
        position = (position[0] + velocity[0] * 0.1, position[1] + velocity[1] * 0.1)
    assert math.hypot(position[0] - 4.0, position[1] - 3.0) < 0.05
    assert tracker.cross_track_error < 0.2
