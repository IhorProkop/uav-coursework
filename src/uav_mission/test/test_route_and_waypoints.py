import math

import pytest

from uav_mission.core.route import Route, RouteError, RouteOffset, route_from_axes
from uav_mission.core.waypoint_tracker import (
    RouteCompletedError,
    WaypointTracker,
    position_error,
)

R03_X = [4.6, 7.0, 8.2, 6.4, 4.6]
R03_Y = [1.4, 0.5, -0.1, -1.4, -0.4]


def test_targets_are_start_minus_offsets():
    route = route_from_axes("R03", R03_X, R03_Y)
    targets = route.targets_from((8.6, 1.5))
    expected = [(4.0, 0.1), (1.6, 1.0), (0.4, 1.6), (2.2, 2.9), (4.0, 1.9)]
    for target, reference in zip(targets, expected):
        assert target == pytest.approx(reference)


def test_targets_keep_route_order():
    route = route_from_axes("R", [1.0, 2.0, 3.0, 4.0], [0.0, 0.0, 0.0, 0.0])
    assert [target[0] for target in route.targets_from((0.0, 0.0))] == [-1.0, -2.0, -3.0, -4.0]


def test_route_with_four_waypoints_is_accepted():
    route = route_from_axes("R", [1.0, 2.0, 3.0, 4.0], [1.0, 1.0, 1.0, 1.0])
    assert len(route.offsets) == 4
    assert route.offsets[0] == RouteOffset(1.0, 1.0)


def test_route_with_fewer_than_four_waypoints_is_rejected():
    with pytest.raises(RouteError):
        route_from_axes("R", [1.0, 2.0, 3.0], [0.0, 0.0, 0.0])


def test_empty_route_is_rejected():
    with pytest.raises(RouteError):
        Route("R", ())


def test_axes_of_different_length_are_rejected():
    with pytest.raises(RouteError):
        route_from_axes("R", [1.0, 2.0, 3.0, 4.0], [0.0, 0.0, 0.0])


def test_position_error_is_euclidean_distance():
    assert position_error((6.949, 0.790), (7.001, 0.801)) == pytest.approx(
        math.sqrt((6.949 - 7.001) ** 2 + (0.790 - 0.801) ** 2)
    )


def tracker(tolerance=0.2):
    return WaypointTracker([(1.0, 0.0), (2.0, 0.0), (2.0, 2.0)], tolerance)


def test_tracker_starts_at_first_target():
    waypoints = tracker()
    assert waypoints.current_index == 0
    assert waypoints.current_target == (1.0, 0.0)
    assert not waypoints.is_complete
    assert waypoints.tolerance == 0.2
    assert len(waypoints.targets) == 3


def test_distance_to_current_target():
    assert tracker().distance_to_current((0.0, 0.0)) == pytest.approx(1.0)


@pytest.mark.parametrize(
    "position, reached",
    [((0.85, 0.0), True), ((0.8, 0.0), True), ((0.79, 0.0), False), ((1.0, 0.21), False)],
)
def test_target_is_reached_within_tolerance_inclusive(position, reached):
    assert tracker(tolerance=0.2).is_reached(position) is reached


def test_confirmation_records_error_and_moves_to_next_target():
    waypoints = tracker()
    record = waypoints.confirm_reached((0.9, 0.05))
    assert record.index == 0
    assert record.target == (1.0, 0.0)
    assert record.actual == (0.9, 0.05)
    assert record.error == pytest.approx(math.hypot(0.1, 0.05))
    assert record.within_tolerance
    assert waypoints.current_index == 1
    assert waypoints.current_target == (2.0, 0.0)


def test_confirmation_outside_tolerance_is_flagged():
    record = tracker(tolerance=0.1).confirm_reached((0.7, 0.0))
    assert not record.within_tolerance


def test_route_is_complete_after_all_confirmations():
    waypoints = tracker()
    for position in [(1.0, 0.0), (2.0, 0.0), (2.0, 2.0)]:
        waypoints.confirm_reached(position)
    assert waypoints.is_complete
    assert waypoints.current_target is None
    assert [record.index for record in waypoints.records] == [0, 1, 2]


def test_completed_route_rejects_further_queries():
    waypoints = WaypointTracker([(1.0, 0.0)], 0.2)
    waypoints.confirm_reached((1.0, 0.0))
    with pytest.raises(RouteCompletedError):
        waypoints.is_reached((1.0, 0.0))
    with pytest.raises(RouteCompletedError):
        waypoints.confirm_reached((1.0, 0.0))


def test_tracker_requires_targets():
    with pytest.raises(ValueError):
        WaypointTracker([], 0.2)


@pytest.mark.parametrize("tolerance", [0.0, -0.1])
def test_tracker_requires_positive_tolerance(tolerance):
    with pytest.raises(ValueError):
        WaypointTracker([(1.0, 0.0)], tolerance)
