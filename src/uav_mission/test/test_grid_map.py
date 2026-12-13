import numpy as np
import pytest

from uav_mission.core.grid_map import GridMap, GridMapError


def empty_map(width=10, height=6, resolution=0.5, origin_x=-1.0, origin_y=2.0):
    return GridMap(np.zeros((height, width)), resolution, origin_x, origin_y)


def test_world_to_cell_uses_floor_of_scaled_offset():
    grid_map = empty_map()
    assert grid_map.world_to_cell(-1.0, 2.0) == (0, 0)
    assert grid_map.world_to_cell(0.74, 3.01) == (2, 3)


def test_world_to_cell_on_cell_boundary_belongs_to_next_cell():
    grid_map = empty_map()
    assert grid_map.world_to_cell(-0.5, 2.5) == (1, 1)


def test_world_to_cell_left_of_origin_is_negative():
    grid_map = empty_map()
    assert grid_map.world_to_cell(-1.01, 1.99) == (-1, -1)


def test_cell_to_world_returns_cell_center():
    grid_map = empty_map()
    assert grid_map.cell_to_world((0, 0)) == pytest.approx((-0.75, 2.25))
    assert grid_map.cell_to_world((2, 3)) == pytest.approx((0.75, 3.25))


def test_cell_center_maps_back_to_same_cell():
    grid_map = empty_map(resolution=0.05, origin_x=-3.33, origin_y=1.27)
    for cell in [(0, 0), (5, 9), (3, 4)]:
        assert grid_map.world_to_cell(*grid_map.cell_to_world(cell)) == cell


def test_contains_cell_checks_bounds():
    grid_map = empty_map(width=10, height=6)
    assert grid_map.contains_cell((0, 0))
    assert grid_map.contains_cell((5, 9))
    assert not grid_map.contains_cell((6, 0))
    assert not grid_map.contains_cell((0, 10))
    assert not grid_map.contains_cell((-1, 0))


def test_contains_point_checks_world_bounds():
    grid_map = empty_map(width=10, height=6, resolution=0.5, origin_x=-1.0, origin_y=2.0)
    assert grid_map.contains_point(3.9, 4.9)
    assert not grid_map.contains_point(4.0, 3.0)
    assert not grid_map.contains_point(0.0, 1.9)


def test_width_and_height_follow_array_shape():
    grid_map = empty_map(width=7, height=3)
    assert grid_map.width == 7
    assert grid_map.height == 3


def test_from_flat_uses_row_major_order():
    grid_map = GridMap.from_flat([0, 100, -1, 0, 0, 100], 3, 2, 1.0, 0.0, 0.0)
    assert grid_map.data.tolist() == [[0, 100, -1], [0, 0, 100]]


def test_occupied_mask_uses_threshold():
    grid_map = GridMap(np.array([[0, 64, 65, 100, -1]]), 1.0, 0.0, 0.0)
    assert grid_map.occupied_mask().tolist() == [[False, False, True, True, False]]


def test_custom_occupied_threshold():
    grid_map = GridMap(np.array([[40, 50, 60]]), 1.0, 0.0, 0.0, occupied_threshold=50)
    assert grid_map.occupied_mask().tolist() == [[False, True, True]]


def test_unknown_mask_marks_negative_values():
    grid_map = GridMap(np.array([[0, -1, 100]]), 1.0, 0.0, 0.0)
    assert grid_map.unknown_mask().tolist() == [[False, True, False]]


def test_from_flat_rejects_wrong_length():
    with pytest.raises(GridMapError):
        GridMap.from_flat([0, 0, 0], 2, 2, 1.0, 0.0, 0.0)


@pytest.mark.parametrize("width, height", [(0, 2), (2, 0), (-1, 2)])
def test_from_flat_rejects_non_positive_size(width, height):
    with pytest.raises(GridMapError):
        GridMap.from_flat([], width, height, 1.0, 0.0, 0.0)


@pytest.mark.parametrize("resolution", [0.0, -0.05])
def test_non_positive_resolution_is_rejected(resolution):
    with pytest.raises(GridMapError):
        GridMap(np.zeros((2, 2)), resolution, 0.0, 0.0)


def test_one_dimensional_data_is_rejected():
    with pytest.raises(GridMapError):
        GridMap(np.zeros(4), 1.0, 0.0, 0.0)


def test_empty_data_is_rejected():
    with pytest.raises(GridMapError):
        GridMap(np.zeros((0, 0)), 1.0, 0.0, 0.0)
