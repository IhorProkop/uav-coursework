import pytest

from uav_mission.core.clearance import cells_by_distance, obstacle_clearance


def test_clearance_is_distance_to_nearest_occupied_cell_edge(make_map):
    grid_map = make_map([".....", "....#", "....."], resolution=0.5)
    assert obstacle_clearance(grid_map, (0.25, 0.75), 3.0) == pytest.approx(1.75)


def test_clearance_inside_occupied_cell_is_zero(make_map):
    grid_map = make_map(["..#.."], resolution=1.0)
    assert obstacle_clearance(grid_map, (2.5, 0.5), 1.0) == 0.0


def test_clearance_beyond_search_distance_is_unknown(make_map):
    grid_map = make_map(["#......."], resolution=1.0)
    assert obstacle_clearance(grid_map, (7.5, 0.5), 2.0) is None


def test_clearance_without_obstacles_is_unknown(make_map):
    assert obstacle_clearance(make_map(["...", "..."]), (1.5, 0.5), 2.0) is None


def test_clearance_outside_map_is_unknown(make_map):
    assert obstacle_clearance(make_map(["#.."]), (40.0, 40.0), 2.0) is None


def test_clearance_needs_positive_search_distance(make_map):
    with pytest.raises(ValueError):
        obstacle_clearance(make_map(["#.."]), (1.5, 0.5), 0.0)


def test_cells_by_distance_start_with_the_cell_itself_and_stay_in_radius():
    cells = cells_by_distance((5, 5), 2)
    assert cells[0] == (5, 5)
    assert set(cells[1:5]) == {(4, 5), (6, 5), (5, 4), (5, 6)}
    assert (3, 3) not in cells
    assert (3, 5) in cells
