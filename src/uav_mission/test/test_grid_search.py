import math

import numpy as np
import pytest

from uav_mission.core.grid_map import GridMap
from uav_mission.core.planning import (
    CellOutsideMapError,
    GoalBlockedError,
    NoPathError,
    PlannerSettings,
    StartBlockedError,
    create_planner,
)
from uav_mission.core.planning.grid_search import BestFirstGridPlanner
from uav_mission.core.planning.heuristics import manhattan
from uav_mission.core.planning.neighborhood import FOUR_CONNECTED
from uav_mission.core.planning_grid import build_planning_grid

ASTAR_4 = PlannerSettings("astar", "manhattan", 4, 1.0)
ASTAR_8 = PlannerSettings("astar", "diagonal", 8, 1.0)
ASTAR_8_EUCLIDEAN = PlannerSettings("astar", "euclidean", 8, 1.0)
WEIGHTED_8 = PlannerSettings("weighted_astar", "diagonal", 8, 1.5)
DIJKSTRA_4 = PlannerSettings("dijkstra", "none", 4, 0.0)
DIJKSTRA_8 = PlannerSettings("dijkstra", "none", 8, 0.0)

ALL_SETTINGS = [ASTAR_4, ASTAR_8, ASTAR_8_EUCLIDEAN, WEIGHTED_8, DIJKSTRA_4, DIJKSTRA_8]

WALL_WITH_GAP = [
    ".......",
    ".......",
    "#####..",
    ".......",
    ".......",
]


def random_grid(seed, size=30, density=0.25):
    generator = np.random.default_rng(seed)
    data = np.where(generator.random((size, size)) < density, 100, 0)
    data[0, 0] = 0
    data[size - 1, size - 1] = 0
    return build_planning_grid(GridMap(data, 1.0, 0.0, 0.0), 0.0)


def assert_valid_path(grid, cells, start, goal, connectivity):
    assert cells[0] == start
    assert cells[-1] == goal
    for previous, current in zip(cells, cells[1:]):
        d_row = abs(current[0] - previous[0])
        d_col = abs(current[1] - previous[1])
        assert max(d_row, d_col) == 1
        if connectivity == 4:
            assert d_row + d_col == 1
        if d_row == 1 and d_col == 1:
            assert grid.is_traversable((previous[0], current[1]))
            assert grid.is_traversable((current[0], previous[1]))
        assert grid.is_traversable(current)


def path_cost(cells):
    return sum(
        math.sqrt(2.0) if a[0] != b[0] and a[1] != b[1] else 1.0
        for a, b in zip(cells, cells[1:])
    )


@pytest.mark.parametrize("settings", ALL_SETTINGS)
def test_path_connects_start_and_goal_with_valid_moves(make_grid, settings):
    grid = make_grid(WALL_WITH_GAP)
    result = create_planner(settings).plan(grid, (0, 0), (4, 0))
    assert_valid_path(grid, result.cells, (0, 0), (4, 0), settings.connectivity)
    assert result.cost == pytest.approx(path_cost(result.cells))


def test_astar_on_empty_four_connected_grid_costs_manhattan_distance(make_grid):
    grid = make_grid(["....."] * 5)
    result = create_planner(ASTAR_4).plan(grid, (0, 0), (4, 3))
    assert result.cost == pytest.approx(7.0)
    assert result.orthogonal_moves == 7
    assert result.diagonal_moves == 0
    assert len(result.cells) == 8


def test_astar_on_empty_eight_connected_grid_uses_diagonal_moves(make_grid):
    grid = make_grid(["....."] * 5)
    result = create_planner(ASTAR_8).plan(grid, (0, 0), (4, 3))
    assert result.cost == pytest.approx(3.0 * math.sqrt(2.0) + 1.0)
    assert result.diagonal_moves == 3
    assert result.orthogonal_moves == 1


def test_four_connected_path_goes_around_wall(make_grid):
    grid = make_grid(WALL_WITH_GAP)
    result = create_planner(ASTAR_4).plan(grid, (0, 0), (4, 0))
    assert result.cost == pytest.approx(14.0)
    assert (2, 5) in result.cells or (2, 6) in result.cells


def test_start_equal_to_goal_gives_single_cell_path(make_grid):
    grid = make_grid(["...", "..."])
    result = create_planner(ASTAR_4).plan(grid, (1, 1), (1, 1))
    assert result.cells == ((1, 1),)
    assert result.cost == 0.0
    assert result.expanded_cells == 1
    assert result.orthogonal_moves == 0


@pytest.mark.parametrize("settings", ALL_SETTINGS)
def test_enclosed_goal_raises_no_path_error(make_grid, settings):
    grid = make_grid(["..#..", "..#..", "..#.."])
    with pytest.raises(NoPathError):
        create_planner(settings).plan(grid, (0, 0), (0, 4))


def test_blocked_start_is_reported(make_grid):
    grid = make_grid(["#..", "..."])
    with pytest.raises(StartBlockedError):
        create_planner(ASTAR_4).plan(grid, (0, 0), (1, 2))


def test_blocked_goal_is_reported(make_grid):
    grid = make_grid(["...", "..#"])
    with pytest.raises(GoalBlockedError):
        create_planner(ASTAR_4).plan(grid, (0, 0), (1, 2))


@pytest.mark.parametrize("start, goal", [((-1, 0), (1, 1)), ((0, 0), (2, 0)), ((0, 3), (0, 0))])
def test_cells_outside_map_are_reported(make_grid, start, goal):
    grid = make_grid(["...", "..."])
    with pytest.raises(CellOutsideMapError):
        create_planner(ASTAR_4).plan(grid, start, goal)


def test_diagonal_move_between_two_obstacles_is_forbidden(make_grid):
    grid = make_grid([".#", "#."])
    with pytest.raises(NoPathError):
        create_planner(ASTAR_8).plan(grid, (0, 0), (1, 1))


def test_diagonal_move_around_obstacle_corner_is_forbidden(make_grid):
    grid = make_grid(["..", "#."])
    result = create_planner(ASTAR_8).plan(grid, (0, 0), (1, 1))
    assert result.cells == ((0, 0), (0, 1), (1, 1))
    assert result.cost == pytest.approx(2.0)
    assert result.diagonal_moves == 0


def test_free_diagonal_move_is_used(make_grid):
    grid = make_grid(["..", ".."])
    result = create_planner(ASTAR_8).plan(grid, (0, 0), (1, 1))
    assert result.cells == ((0, 0), (1, 1))
    assert result.cost == pytest.approx(math.sqrt(2.0))


def test_known_free_detour_is_preferred_over_expensive_unknown_cells(make_grid):
    grid = make_grid([".???.", "....."], unknown_cost_factor=5.0)
    result = create_planner(ASTAR_4).plan(grid, (0, 0), (0, 4))
    assert all(not grid.unknown[cell] for cell in result.cells)
    assert result.cost == pytest.approx(6.0)


def test_unknown_cells_are_crossed_when_there_is_no_other_way(make_grid):
    grid = make_grid([".?."], unknown_cost_factor=5.0)
    result = create_planner(ASTAR_4).plan(grid, (0, 0), (0, 2))
    assert result.cells == ((0, 0), (0, 1), (0, 2))
    assert result.cost == pytest.approx(6.0)


def test_unknown_cells_block_path_when_not_allowed(make_grid):
    grid = make_grid([".?."], allow_unknown=False)
    with pytest.raises(NoPathError):
        create_planner(ASTAR_4).plan(grid, (0, 0), (0, 2))


@pytest.mark.parametrize("seed", range(8))
@pytest.mark.parametrize("astar, dijkstra", [(ASTAR_4, DIJKSTRA_4), (ASTAR_8, DIJKSTRA_8)])
def test_astar_is_optimal_and_expands_no_more_cells_than_dijkstra(seed, astar, dijkstra):
    grid = random_grid(seed)
    start, goal = (0, 0), (grid.height - 1, grid.width - 1)
    try:
        reference = create_planner(dijkstra).plan(grid, start, goal)
    except NoPathError:
        with pytest.raises(NoPathError):
            create_planner(astar).plan(grid, start, goal)
        return
    result = create_planner(astar).plan(grid, start, goal)
    assert result.cost == pytest.approx(reference.cost)
    assert result.expanded_cells <= reference.expanded_cells
    assert_valid_path(grid, result.cells, start, goal, astar.connectivity)


@pytest.mark.parametrize("seed", range(8))
def test_euclidean_heuristic_gives_optimal_cost_on_eight_connected_grid(seed):
    grid = random_grid(seed)
    start, goal = (0, 0), (grid.height - 1, grid.width - 1)
    try:
        reference = create_planner(DIJKSTRA_8).plan(grid, start, goal)
    except NoPathError:
        return
    result = create_planner(ASTAR_8_EUCLIDEAN).plan(grid, start, goal)
    assert result.cost == pytest.approx(reference.cost)


@pytest.mark.parametrize("seed", range(8))
def test_weighted_astar_cost_stays_within_weight_bound(seed):
    grid = random_grid(seed)
    start, goal = (0, 0), (grid.height - 1, grid.width - 1)
    try:
        optimal = create_planner(ASTAR_8).plan(grid, start, goal)
    except NoPathError:
        return
    weighted = create_planner(WEIGHTED_8).plan(grid, start, goal)
    assert optimal.cost - 1e-9 <= weighted.cost <= 1.5 * optimal.cost + 1e-9
    assert_valid_path(grid, weighted.cells, start, goal, 8)


def test_weighted_astar_expands_fewer_cells_around_obstacle(make_grid):
    rows = ["." * 40 for _ in range(40)]
    for row in range(5, 35):
        rows[row] = "." * 20 + "#" + "." * 19
    grid = make_grid(rows)
    start, goal = (20, 2), (20, 37)
    optimal = create_planner(ASTAR_8).plan(grid, start, goal)
    weighted = create_planner(WEIGHTED_8).plan(grid, start, goal)
    exhaustive = create_planner(DIJKSTRA_8).plan(grid, start, goal)
    assert weighted.expanded_cells < optimal.expanded_cells < exhaustive.expanded_cells


def test_planning_time_is_measured(make_grid):
    grid = make_grid(["....."] * 5)
    result = create_planner(ASTAR_4).plan(grid, (0, 0), (4, 4))
    assert result.planning_time_ms >= 0.0


def test_repeated_planning_gives_identical_path(make_grid):
    grid = make_grid(WALL_WITH_GAP)
    planner = create_planner(ASTAR_4)
    assert planner.plan(grid, (0, 0), (4, 0)).cells == planner.plan(grid, (0, 0), (4, 0)).cells


def test_negative_heuristic_weight_is_rejected():
    with pytest.raises(ValueError):
        BestFirstGridPlanner("custom", FOUR_CONNECTED, manhattan, -1.0)


def test_planner_exposes_its_configuration():
    planner = BestFirstGridPlanner("custom", FOUR_CONNECTED, manhattan, 2.0)
    assert planner.name == "custom"
    assert planner.neighborhood is FOUR_CONNECTED
    assert planner.heuristic_weight == 2.0
