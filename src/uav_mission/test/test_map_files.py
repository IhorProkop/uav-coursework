import numpy as np
import pytest

from uav_mission.core.grid_map import FREE_VALUE, OCCUPIED_VALUE, UNKNOWN_VALUE, GridMap
from uav_mission.core.map_files import MAP_IMAGE, MAP_METADATA, load_map, map_pixels, save_map


def sample_map():
    data = np.array(
        [
            [FREE_VALUE, OCCUPIED_VALUE, UNKNOWN_VALUE],
            [30, 70, FREE_VALUE],
        ]
    )
    return GridMap(data, 0.05, -9.6, -3.0)


def test_pixels_follow_map_server_convention_with_top_row_first():
    pixels = map_pixels(sample_map())
    assert pixels.tolist() == [[254, 0, 254], [254, 0, 205]]


def test_map_round_trip_keeps_geometry_and_classes(tmp_path):
    metadata = save_map(tmp_path, sample_map())
    assert (tmp_path / MAP_IMAGE).exists()
    assert (tmp_path / MAP_METADATA).exists()
    assert metadata["origin"] == [-9.6, -3.0, 0.0]
    loaded = load_map(tmp_path)
    assert loaded.resolution == pytest.approx(0.05)
    assert loaded.origin_x == pytest.approx(-9.6)
    assert loaded.origin_y == pytest.approx(-3.0)
    assert loaded.data.tolist() == [
        [FREE_VALUE, OCCUPIED_VALUE, UNKNOWN_VALUE],
        [FREE_VALUE, OCCUPIED_VALUE, FREE_VALUE],
    ]


def test_only_binary_pgm_is_accepted(tmp_path):
    save_map(tmp_path, sample_map())
    (tmp_path / MAP_IMAGE).write_bytes(b"P2\n3 2\n255\n0 0 0 0 0 0\n")
    with pytest.raises(ValueError):
        load_map(tmp_path)
