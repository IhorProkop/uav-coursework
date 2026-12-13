import math

from uav_mission.core.scan_analysis import min_range_in_sector, min_valid_range

FULL_CIRCLE_BEAMS = 8
ANGLE_MIN = -math.pi
ANGLE_INCREMENT = 2.0 * math.pi / FULL_CIRCLE_BEAMS


def scan_with(values):
    ranges = [5.0] * FULL_CIRCLE_BEAMS
    for index, value in values.items():
        ranges[index] = value
    return ranges


def sector_minimum(ranges, center, half_width=math.radians(30.0)):
    return min_range_in_sector(ranges, ANGLE_MIN, ANGLE_INCREMENT, 0.1, 10.0, center, half_width)


def test_minimum_of_valid_ranges():
    assert min_valid_range([3.0, 1.2, 7.5], 0.1, 10.0) == 1.2


def test_invalid_readings_are_ignored():
    ranges = [math.inf, math.nan, 0.02, 15.0, 2.5, -1.0]
    assert min_valid_range(ranges, 0.1, 10.0) == 2.5


def test_range_limits_are_inclusive():
    assert min_valid_range([0.1, 10.0], 0.1, 10.0) == 0.1


def test_scan_without_valid_readings_gives_none():
    assert min_valid_range([math.inf, math.nan], 0.1, 10.0) is None
    assert min_valid_range([], 0.1, 10.0) is None


def test_sector_ahead_uses_only_forward_beams():
    ranges = scan_with({4: 1.5, 0: 0.4})
    assert sector_minimum(ranges, 0.0) == 1.5


def test_sector_to_the_left_uses_left_beam():
    ranges = scan_with({6: 0.9})
    assert sector_minimum(ranges, math.pi / 2.0) == 0.9
    assert sector_minimum(ranges, -math.pi / 2.0) == 5.0


def test_sector_wraps_around_rear_direction():
    ranges = scan_with({0: 0.7})
    assert sector_minimum(ranges, math.pi) == 0.7
    assert sector_minimum(ranges, -math.pi + 0.05) == 0.7


def test_wide_sector_includes_neighbouring_beams():
    ranges = scan_with({5: 0.8})
    assert sector_minimum(ranges, 0.0) == 5.0
    assert sector_minimum(ranges, 0.0, half_width=math.radians(50.0)) == 0.8


def test_sector_ignores_invalid_readings():
    ranges = scan_with({4: math.inf})
    assert sector_minimum(ranges, 0.0) is None


def test_empty_sector_gives_none():
    assert sector_minimum([], 0.0) is None
