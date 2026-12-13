import numpy as np
import pytest

from uav_mission.core.grid_map import GridMap
from uav_mission.core.path_processing import (
    SmoothingMode,
    cells_to_points,
    remove_collinear_points,
    segment_is_clear,
    shortcut_pass,
    smooth_path,
    smoothing_mode_by_name,
    traversed_cells,
)

STAIRCASE = [
    (0.5, 0.5),
    (1.5, 0.5),
    (1.5, 1.5),
    (2.5, 1.5),
    (2.5, 2.5),
    (3.5, 2.5),
    (3.5, 3.5),
    (4.5, 3.5),
    (4.5, 4.5),
]


def unit_map(width=8, height=8, origin_x=0.0, origin_y=0.0, resolution=1.0):
    return GridMap(np.zeros((height, width)), resolution, origin_x, origin_y)


def test_cells_are_converted_to_cell_centers():
    assert cells_to_points(unit_map(), [(0, 0), (2, 1)]) == [(0.5, 0.5), (1.5, 2.5)]


def test_collinear_points_on_straight_line_are_removed():
    points = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
    assert remove_collinear_points(points) == [(0.0, 0.0), (3.0, 0.0)]


def test_collinear_points_on_diagonal_line_are_removed():
    points = [(0.0, 0.0), (1.0, 1.0), (2.0, 2.0)]
    assert remove_collinear_points(points) == [(0.0, 0.0), (2.0, 2.0)]


def test_corner_point_is_kept():
    points = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (2.0, 2.0)]
    assert remove_collinear_points(points) == [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]


def test_reversal_point_is_kept():
    points = [(0.0, 0.0), (2.0, 0.0), (1.0, 0.0)]
    assert remove_collinear_points(points) == points


@pytest.mark.parametrize("points", [[], [(1.0, 1.0)], [(0.0, 0.0), (1.0, 1.0)]])
def test_short_paths_are_returned_unchanged(points):
    assert remove_collinear_points(points) == points


def test_horizontal_segment_visits_cells_in_order():
    cells = list(traversed_cells(unit_map(), (0.5, 0.5), (3.5, 0.5)))
    assert cells == [(0, 0), (0, 1), (0, 2), (0, 3)]


def test_vertical_segment_in_negative_direction():
    cells = list(traversed_cells(unit_map(), (0.5, 2.5), (0.5, 0.5)))
    assert cells == [(2, 0), (1, 0), (0, 0)]


def test_segment_inside_single_cell():
    assert list(traversed_cells(unit_map(), (0.2, 0.2), (0.8, 0.6))) == [(0, 0)]


def test_diagonal_segment_through_cell_corner_includes_both_side_cells():
    cells = set(traversed_cells(unit_map(), (0.5, 0.5), (1.5, 1.5)))
    assert cells == {(0, 0), (0, 1), (1, 0), (1, 1)}


def test_shallow_segment_visits_every_touched_cell():
    cells = list(traversed_cells(unit_map(), (0.5, 0.5), (3.5, 1.25)))
    assert cells == [(0, 0), (0, 1), (0, 2), (1, 2), (1, 3)]


def test_traversal_respects_origin_and_resolution():
    grid_map = unit_map(origin_x=-1.0, origin_y=-1.0, resolution=0.5)
    cells = list(traversed_cells(grid_map, (-0.9, -0.9), (0.1, -0.9)))
    assert cells == [(0, 0), (0, 1), (0, 2)]


@pytest.mark.parametrize("seed", range(20))
def test_traversal_covers_all_densely_sampled_cells(seed):
    generator = np.random.default_rng(seed)
    grid_map = unit_map(width=20, height=20, resolution=0.25)
    start = tuple(generator.uniform(0.1, 4.9, 2))
    end = tuple(generator.uniform(0.1, 4.9, 2))
    visited = list(traversed_cells(grid_map, start, end))
    sampled = {
        grid_map.world_to_cell(
            start[0] + ratio * (end[0] - start[0]), start[1] + ratio * (end[1] - start[1])
        )
        for ratio in np.linspace(0.0, 1.0, 2000)
    }
    assert sampled <= set(visited)
    assert visited[0] == grid_map.world_to_cell(*start)
    assert visited[-1] == grid_map.world_to_cell(*end)
    assert len(visited) <= 2 * (len(sampled) + 2)


def test_segment_through_free_cells_is_clear(make_grid):
    grid = make_grid(["....", "....", "...."])
    assert segment_is_clear(grid, (0.5, 0.5), (3.5, 2.5))


def test_segment_through_obstacle_is_not_clear(make_grid):
    grid = make_grid(["....", ".#..", "...."])
    assert not segment_is_clear(grid, (0.5, 1.5), (3.5, 1.5))


def test_segment_touching_obstacle_corner_is_not_clear(make_grid):
    grid = make_grid(["..", "#."])
    assert not segment_is_clear(grid, (0.5, 0.5), (1.5, 1.5))


def test_segment_leaving_map_is_not_clear(make_grid):
    grid = make_grid(["...", "..."])
    assert not segment_is_clear(grid, (0.5, 0.5), (5.5, 0.5))


def test_shortcut_pass_skips_every_other_corner_in_free_space(make_grid):
    grid = make_grid(["......"] * 6)
    shortened = shortcut_pass(STAIRCASE, grid)
    assert shortened == [STAIRCASE[0], STAIRCASE[2], STAIRCASE[4], STAIRCASE[6], STAIRCASE[8]]


def test_shortcut_pass_keeps_point_needed_to_avoid_obstacle(make_grid):
    grid = make_grid(["...", ".#.", "..."])
    corner_path = [(0.5, 0.5), (2.5, 0.5), (2.5, 2.5)]
    assert shortcut_pass(corner_path, grid) == corner_path


def test_shortcut_pass_returns_short_path_unchanged(make_grid):
    grid = make_grid(["..", ".."])
    assert shortcut_pass([(0.5, 0.5), (1.5, 1.5)], grid) == [(0.5, 0.5), (1.5, 1.5)]


def test_disabled_smoothing_returns_original_points(make_grid):
    grid = make_grid(["......"] * 6)
    result = smooth_path(STAIRCASE, grid, SmoothingMode.OFF)
    assert list(result.points) == STAIRCASE
    assert result.passes == 0


def test_single_pass_smoothing_runs_exactly_once(make_grid):
    grid = make_grid(["......"] * 6)
    result = smooth_path(STAIRCASE, grid, SmoothingMode.SINGLE_PASS)
    assert len(result.points) == 5
    assert result.passes == 1


def test_smoothing_until_stable_reaches_straight_line_in_free_space(make_grid):
    grid = make_grid(["......"] * 6)
    result = smooth_path(STAIRCASE, grid, SmoothingMode.UNTIL_STABLE)
    assert list(result.points) == [STAIRCASE[0], STAIRCASE[-1]]
    assert result.passes == 4


def test_smoothing_modes_are_ordered_by_number_of_points(make_grid):
    grid = make_grid(["......"] * 6)
    off = smooth_path(STAIRCASE, grid, SmoothingMode.OFF)
    single = smooth_path(STAIRCASE, grid, SmoothingMode.SINGLE_PASS)
    stable = smooth_path(STAIRCASE, grid, SmoothingMode.UNTIL_STABLE)
    assert len(stable.points) < len(single.points) < len(off.points)


def test_smoothed_path_never_crosses_obstacles(make_grid):
    grid = make_grid(
        [
            "......",
            "......",
            "####..",
            "......",
            "......",
            "......",
        ]
    )
    path = [(0.5, 0.5), (4.5, 0.5), (4.5, 1.5), (4.5, 2.5), (4.5, 4.5), (0.5, 4.5)]
    result = smooth_path(path, grid, SmoothingMode.UNTIL_STABLE)
    assert result.points[0] == path[0]
    assert result.points[-1] == path[-1]
    for start, end in zip(result.points, result.points[1:]):
        assert segment_is_clear(grid, start, end)
    assert len(result.points) < len(path)


def test_smoothing_keeps_endpoints(make_grid):
    grid = make_grid(["......"] * 6)
    result = smooth_path(STAIRCASE, grid, SmoothingMode.UNTIL_STABLE)
    assert result.points[0] == STAIRCASE[0]
    assert result.points[-1] == STAIRCASE[-1]


@pytest.mark.parametrize(
    "name, mode",
    [
        ("off", SmoothingMode.OFF),
        ("single_pass", SmoothingMode.SINGLE_PASS),
        ("until_stable", SmoothingMode.UNTIL_STABLE),
    ],
)
def test_smoothing_mode_lookup_by_name(name, mode):
    assert smoothing_mode_by_name(name) is mode


def test_unknown_smoothing_mode_is_rejected():
    with pytest.raises(ValueError):
        smoothing_mode_by_name("spline")
