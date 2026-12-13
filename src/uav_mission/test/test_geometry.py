import math

import pytest

from uav_mission.core.geometry import (
    closest_point_on_segment,
    distance,
    heading,
    normalize_angle,
    polyline_length,
)


def test_distance_between_points():
    assert distance((0.0, 0.0), (3.0, 4.0)) == pytest.approx(5.0)


def test_distance_to_same_point_is_zero():
    assert distance((1.5, -2.0), (1.5, -2.0)) == 0.0


def test_polyline_length_sums_segments():
    assert polyline_length([(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]) == pytest.approx(7.0)


@pytest.mark.parametrize("points", [[], [(1.0, 1.0)]])
def test_polyline_length_of_degenerate_path_is_zero(points):
    assert polyline_length(points) == 0.0


def test_heading_points_along_positive_y():
    assert heading((0.0, 0.0), (0.0, 2.0)) == pytest.approx(math.pi / 2.0)


@pytest.mark.parametrize(
    "angle, expected",
    [
        (0.0, 0.0),
        (3.0 * math.pi / 2.0, -math.pi / 2.0),
        (-3.0 * math.pi / 2.0, math.pi / 2.0),
        (2.0 * math.pi, 0.0),
    ],
)
def test_normalize_angle_wraps_into_half_open_range(angle, expected):
    assert normalize_angle(angle) == pytest.approx(expected, abs=1e-9)


def test_closest_point_inside_segment():
    point, ratio = closest_point_on_segment((1.0, 1.0), (0.0, 0.0), (4.0, 0.0))
    assert point == pytest.approx((1.0, 0.0))
    assert ratio == pytest.approx(0.25)


def test_closest_point_is_clamped_to_segment_start():
    point, ratio = closest_point_on_segment((-2.0, 1.0), (0.0, 0.0), (4.0, 0.0))
    assert point == (0.0, 0.0)
    assert ratio == 0.0


def test_closest_point_is_clamped_to_segment_end():
    point, ratio = closest_point_on_segment((9.0, 1.0), (0.0, 0.0), (4.0, 0.0))
    assert point == (4.0, 0.0)
    assert ratio == 1.0


def test_closest_point_on_zero_length_segment():
    point, ratio = closest_point_on_segment((1.0, 1.0), (2.0, 2.0), (2.0, 2.0))
    assert point == (2.0, 2.0)
    assert ratio == 0.0
