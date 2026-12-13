import math

import numpy as np
import pytest

from uav_mission.core.frames import RigidTransform, quaternion_from_yaw
from uav_mission.core.grid_map import FREE_VALUE, OCCUPIED_VALUE, GridMap
from uav_mission.core.obstacle_layer import ObstacleLayer
from uav_mission.core.scan_projection import scan_hit_points


def sensor_at(x, y, yaw):
    return RigidTransform.from_pose((x, y, 1.5), quaternion_from_yaw(yaw))


def test_beam_ahead_is_projected_into_map_frame():
    points = scan_hit_points([2.0], 0.0, 0.1, 0.1, 10.0, sensor_at(1.0, 1.0, 0.0), 5.0)
    assert points == [pytest.approx((3.0, 1.0))]


def test_sensor_rotation_turns_the_beam():
    points = scan_hit_points([2.0], 0.0, 0.1, 0.1, 10.0, sensor_at(0.0, 0.0, math.pi / 2), 5.0)
    assert points[0] == pytest.approx((0.0, 2.0), abs=1e-9)


def test_beam_angles_follow_the_increment():
    ranges = [1.0, 1.0, 1.0]
    points = scan_hit_points(
        ranges, -math.pi / 2, math.pi / 2, 0.1, 10.0, RigidTransform.identity(), 5.0
    )
    assert points[0] == pytest.approx((0.0, -1.0), abs=1e-9)
    assert points[1] == pytest.approx((1.0, 0.0), abs=1e-9)
    assert points[2] == pytest.approx((0.0, 1.0), abs=1e-9)


@pytest.mark.parametrize("value", [math.inf, math.nan, 0.05, 10.0, 6.0])
def test_invalid_far_and_no_return_beams_are_skipped(value):
    points = scan_hit_points([value], 0.0, 0.1, 0.1, 10.0, RigidTransform.identity(), 5.0)
    assert points == []


def test_layer_confirms_cells_after_enough_hits():
    layer = ObstacleLayer(0.5, 2)
    layer.add_points([(1.1, 1.1)])
    assert layer.confirmed_cells() == set()
    layer.add_points([(1.2, 1.4)])
    assert layer.confirmed_cells() == {(2, 2)}
    assert layer.confirmed_points() == {(1.25, 1.25)}
    assert layer.resolution == 0.5


def test_repeated_points_in_one_scan_count_once():
    layer = ObstacleLayer(0.5, 2)
    layer.add_points([(1.1, 1.1), (1.2, 1.2), (1.3, 1.3)])
    assert layer.confirmed_cells() == set()


def test_negative_coordinates_use_floor():
    layer = ObstacleLayer(1.0, 1)
    layer.add_points([(-0.2, -1.5)])
    assert layer.confirmed_cells() == {(-1, -2)}


def test_layer_marks_cells_on_a_copy_of_the_map():
    grid_map = GridMap(np.zeros((4, 4), dtype=int), 1.0, -2.0, -2.0)
    layer = ObstacleLayer(1.0, 1)
    layer.add_points([(0.5, 0.5), (50.0, 50.0)])
    merged = layer.merged_with(grid_map)
    assert merged.data[2, 2] == OCCUPIED_VALUE
    assert int((merged.data == OCCUPIED_VALUE).sum()) == 1
    assert grid_map.data[2, 2] == FREE_VALUE
    assert merged.origin_x == -2.0 and merged.resolution == 1.0


def test_clear_forgets_all_hits():
    layer = ObstacleLayer(1.0, 1)
    layer.add_points([(0.5, 0.5)])
    layer.clear()
    assert layer.confirmed_cells() == set()


@pytest.mark.parametrize("resolution, hits", [(0.0, 1), (-1.0, 1), (0.1, 0)])
def test_layer_rejects_bad_settings(resolution, hits):
    with pytest.raises(ValueError):
        ObstacleLayer(resolution, hits)
