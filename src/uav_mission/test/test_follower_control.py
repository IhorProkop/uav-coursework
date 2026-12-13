import math

import pytest

from uav_mission.core.follower_control import FollowerController, FollowerSettings
from uav_mission.core.geometry import distance
from uav_mission.core.path_tracking import PathTracker
from uav_mission.core.velocity import SpeedProfile, speed_of

SPEED_LIMIT = 0.6


def settings(tolerance=0.2, max_acceleration=0.0, corner_speed=0.3):
    return FollowerSettings(
        lookahead_distance=0.4,
        search_window=1.0,
        goal_speed=SpeedProfile(SPEED_LIMIT, 0.1, 0.8),
        corner_speed=SpeedProfile(SPEED_LIMIT, corner_speed, 1.0),
        max_acceleration=max_acceleration,
        arrival_tolerance=tolerance,
    )


def simulate(controller, start, time_step=0.1, steps=3000):
    position = start
    speeds = []
    for _ in range(steps):
        command = controller.step(position, time_step)
        speeds.append(command.speed)
        if command.arrived:
            return position, speeds, command
        position = (
            position[0] + command.velocity[0] * time_step,
            position[1] + command.velocity[1] * time_step,
        )
    raise AssertionError("goal was not reached")


def test_controller_without_path_commands_zero():
    controller = FollowerController(settings())
    command = controller.step((0.0, 0.0), 0.1)
    assert command.velocity == (0.0, 0.0)
    assert not command.arrived
    assert not controller.has_path
    assert controller.goal is None


def test_controller_reaches_goal_within_tolerance_and_stops():
    controller = FollowerController(settings())
    controller.set_path([(0.0, 0.0), (3.0, 0.0), (3.0, 2.0)])
    assert controller.goal == (3.0, 2.0)
    position, speeds, command = simulate(controller, (0.0, 0.0))
    assert distance(position, (3.0, 2.0)) <= 0.2
    assert command.velocity == (0.0, 0.0)
    assert max(speeds) <= SPEED_LIMIT + 1e-9


def test_speed_decreases_while_approaching_goal():
    controller = FollowerController(settings())
    controller.set_path([(0.0, 0.0), (4.0, 0.0)])
    _, speeds, _ = simulate(controller, (0.0, 0.0))
    moving = [speed for speed in speeds if speed > 0.0]
    assert moving[len(moving) // 2] == pytest.approx(SPEED_LIMIT)
    assert moving[-1] < 0.25


def test_speed_is_reduced_before_a_corner():
    path = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)]
    near = FollowerController(settings())
    near.set_path(path)
    far = FollowerController(settings())
    far.set_path(path)
    near_corner = near.step((3.95, 0.0), 0.1)
    far_from_corner = far.step((1.0, 0.0), 0.1)
    assert near_corner.speed == pytest.approx(0.3)
    assert far_from_corner.speed == pytest.approx(SPEED_LIMIT)


def test_corner_speed_does_not_stop_exactly_on_a_vertex():
    controller = FollowerController(settings())
    controller.set_path([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
    controller.step((1.0, 0.0), 0.1)
    command = controller.step((2.0, 0.0), 0.1)
    assert command.speed > 0.0


def test_acceleration_limit_ramps_speed_up():
    controller = FollowerController(settings(max_acceleration=0.5))
    controller.set_path([(0.0, 0.0), (5.0, 0.0)])
    first = controller.step((0.0, 0.0), 0.1)
    second = controller.step((0.0, 0.0), 0.1)
    assert first.speed == pytest.approx(0.05)
    assert second.speed == pytest.approx(0.10)


def test_hold_and_clear_reset_the_ramp():
    controller = FollowerController(settings(max_acceleration=0.5))
    controller.set_path([(0.0, 0.0), (5.0, 0.0)])
    controller.step((0.0, 0.0), 0.1)
    controller.hold()
    assert controller.step((0.0, 0.0), 0.1).speed == pytest.approx(0.05)
    controller.clear_path()
    assert not controller.has_path
    assert controller.step((0.0, 0.0), 0.1).velocity == (0.0, 0.0)


def test_cross_track_error_is_reported():
    controller = FollowerController(settings())
    controller.set_path([(0.0, 0.0), (5.0, 0.0)])
    command = controller.step((1.0, 0.3), 0.1)
    assert command.cross_track_error == pytest.approx(0.3)
    assert command.distance_to_goal == pytest.approx(math.hypot(4.0, 0.3))


def test_lookahead_at_path_end_aims_at_goal():
    controller = FollowerController(settings(tolerance=0.05))
    controller.set_path([(0.0, 0.0), (0.3, 0.0)])
    command = controller.step((0.3, 0.1), 0.1)
    assert speed_of(command.velocity) > 0.0
    assert command.velocity[1] < 0.0


def test_settings_reject_non_positive_tolerance():
    with pytest.raises(ValueError):
        settings(tolerance=0.0)


def test_tracker_reports_distance_to_next_corner():
    tracker = PathTracker([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)], 0.4)
    tracker.update((0.5, 0.0))
    assert tracker.distance_to_next_corner() == pytest.approx(1.5)
    tracker.update((2.0, 1.0))
    assert math.isinf(tracker.distance_to_next_corner())


def test_tracker_returns_points_after_an_arc_length():
    tracker = PathTracker([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)], 0.4)
    assert tracker.points_after(1.0) == [(1.0, 0.0), (2.0, 0.0), (2.0, 2.0)]
    assert tracker.points_after(3.0) == [(2.0, 1.0), (2.0, 2.0)]
    assert tracker.points_after(99.0) == [(2.0, 2.0)]
    assert tracker.points_after(-1.0)[0] == (0.0, 0.0)


def corner_settings(corner_lookahead):
    return FollowerSettings(
        lookahead_distance=0.5,
        search_window=1.5,
        goal_speed=SpeedProfile(SPEED_LIMIT, 0.1, 0.8),
        corner_speed=SpeedProfile(SPEED_LIMIT, 0.3, 0.8),
        max_acceleration=0.6,
        arrival_tolerance=0.2,
        corner_lookahead_distance=corner_lookahead,
    )


def deepest_cut(corner_lookahead):
    controller = FollowerController(corner_settings(corner_lookahead))
    controller.set_path([(0.0, 0.0), (3.0, 0.0), (3.0, 3.0)])
    position = (0.0, 0.0)
    cut = 0.0
    for _ in range(3000):
        command = controller.step(position, 0.05)
        if command.arrived:
            return cut
        position = (
            position[0] + command.velocity[0] * 0.05,
            position[1] + command.velocity[1] * 0.05,
        )
        if position[0] < 3.0 and position[1] > 0.0:
            cut = max(cut, min(3.0 - position[0], position[1]))
    raise AssertionError("goal was not reached")


def test_corner_lookahead_reduces_corner_cutting():
    assert deepest_cut(0.15) < 0.5 * deepest_cut(None)
    assert deepest_cut(0.15) < 0.05


def test_lookahead_shrinks_only_near_corners():
    settings = corner_settings(0.2)
    assert settings.lookahead_for_corner(math.inf) == 0.5
    assert settings.lookahead_for_corner(2.0) == 0.5
    assert settings.lookahead_for_corner(0.3) == 0.3
    assert settings.lookahead_for_corner(0.05) == 0.2
    assert corner_settings(None).lookahead_for_corner(0.05) == 0.5


@pytest.mark.parametrize("value", [0.0, 0.6])
def test_corner_lookahead_must_fit_regular_lookahead(value):
    with pytest.raises(ValueError):
        corner_settings(value)


def test_tracker_target_point_accepts_custom_lookahead():
    tracker = PathTracker([(0.0, 0.0), (2.0, 0.0)], 0.5)
    assert tracker.lookahead_distance == 0.5
    assert tracker.target_point() == (0.5, 0.0)
    assert tracker.target_point(0.2) == (0.2, 0.0)
