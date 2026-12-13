import math

import pytest

from uav_mission.core.path_metrics import count_grid_moves, count_turns
from uav_mission.core.path_validation import first_blocked_segment, path_is_clear


def test_grid_moves_are_split_into_orthogonal_and_diagonal():
    cells = [(0, 0), (0, 1), (1, 2), (2, 2), (3, 3)]
    assert count_grid_moves(cells) == (2, 2)


@pytest.mark.parametrize("cells", [[], [(3, 3)]])
def test_path_without_moves_has_zero_counts(cells):
    assert count_grid_moves(cells) == (0, 0)


def test_straight_path_has_no_turns():
    assert count_turns([(0.0, 0.0), (1.0, 0.0), (5.0, 0.0)]) == 0


def test_single_corner_is_one_turn():
    assert count_turns([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]) == 1


def test_staircase_turns_at_every_inner_point():
    points = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (2.0, 1.0), (2.0, 2.0)]
    assert count_turns(points) == 3


def test_repeated_points_do_not_count_as_turns():
    points = [(0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
    assert count_turns(points) == 0


def test_direction_change_below_threshold_is_ignored():
    points = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.005)]
    assert count_turns(points) == 0
    assert count_turns(points, threshold=math.radians(0.1)) == 1


@pytest.mark.parametrize("points", [[], [(0.0, 0.0)], [(0.0, 0.0), (1.0, 1.0)]])
def test_short_paths_have_no_turns(points):
    assert count_turns(points) == 0


def test_clear_path_has_no_blocked_segment(make_grid):
    grid = make_grid(["....", "....", "...."])
    points = [(0.5, 0.5), (3.5, 0.5), (3.5, 2.5)]
    assert first_blocked_segment(points, grid) is None
    assert path_is_clear(points, grid)


def test_index_of_first_blocked_segment_is_reported(make_grid):
    grid = make_grid(["....", "...#", "...."])
    points = [(0.5, 0.5), (3.5, 0.5), (3.5, 2.5), (0.5, 2.5)]
    assert first_blocked_segment(points, grid) == 1
    assert not path_is_clear(points, grid)


def test_segments_before_current_one_are_not_checked(make_grid):
    grid = make_grid([".#..", "....", "...."])
    points = [(0.5, 0.5), (3.5, 0.5), (3.5, 2.5)]
    assert first_blocked_segment(points, grid) == 0
    assert first_blocked_segment(points, grid, first_segment=1) is None
    assert path_is_clear(points, grid, first_segment=1)


def test_path_with_single_point_is_clear(make_grid):
    grid = make_grid(["..", ".."])
    assert path_is_clear([(0.5, 0.5)], grid)
