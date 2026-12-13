import pytest

from uav_mission.core.planning_grid import BLOCKED_COST, build_planning_grid


def test_occupied_cell_is_not_traversable(make_grid):
    grid = make_grid(["...", ".#.", "..."])
    assert not grid.is_traversable((1, 1))
    assert grid.is_traversable((0, 0))


def test_safety_margin_blocks_neighbouring_cells(make_grid):
    grid = make_grid([".....", ".....", "..#..", ".....", "....."], margin=1.0)
    assert not grid.is_traversable((2, 1))
    assert not grid.is_traversable((1, 2))
    assert grid.is_traversable((1, 1))
    assert grid.is_traversable((2, 0))


def test_margin_is_converted_using_map_resolution(make_grid):
    rows = ["." * 21 for _ in range(21)]
    rows[10] = "." * 10 + "#" + "." * 10
    grid = make_grid(rows, margin=0.5, resolution=0.1)
    assert not grid.is_traversable((10, 5))
    assert grid.is_traversable((10, 4))


def test_unknown_cell_gets_increased_cost(make_grid):
    grid = make_grid([".?."], unknown_cost_factor=4.0)
    assert grid.traversal_costs == [1.0, 4.0, 1.0]
    assert grid.is_traversable((0, 1))


def test_unknown_cell_is_blocked_when_not_allowed(make_grid):
    grid = make_grid([".?."], allow_unknown=False)
    assert grid.traversal_costs[1] == BLOCKED_COST
    assert not grid.is_traversable((0, 1))


def test_unknown_cell_inside_margin_is_blocked(make_grid):
    grid = make_grid(["#?."], margin=1.0)
    assert not grid.is_traversable((0, 1))
    assert not grid.unknown[0, 1]


def test_cell_outside_map_is_not_traversable(make_grid):
    grid = make_grid(["..", ".."])
    assert not grid.is_traversable((2, 0))
    assert not grid.is_traversable((0, -1))


def test_grid_reports_map_size(make_grid):
    grid = make_grid(["...", "..."])
    assert grid.width == 3
    assert grid.height == 2


def test_cost_factor_below_one_is_rejected(make_map):
    with pytest.raises(ValueError):
        build_planning_grid(make_map(["..."]), 0.0, unknown_cost_factor=0.5)


def test_negative_margin_is_rejected(make_map):
    with pytest.raises(ValueError):
        build_planning_grid(make_map(["..."]), -0.1)
