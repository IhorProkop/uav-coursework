import math

import numpy as np
import pytest

from uav_mission.core.inflation import inflate_mask, margin_to_cells


def single_cell_mask(size=7, row=3, col=3):
    mask = np.zeros((size, size), dtype=bool)
    mask[row, col] = True
    return mask


def brute_force_inflation(mask, radius):
    height, width = mask.shape
    result = np.zeros_like(mask)
    for row, col in zip(*np.nonzero(mask)):
        for other_row in range(height):
            for other_col in range(width):
                if math.hypot(other_row - row, other_col - col) <= radius + 1e-9:
                    result[other_row, other_col] = True
    return result


@pytest.mark.parametrize(
    "margin, resolution, expected",
    [(0.6, 0.05, 12), (0.5, 0.05, 10), (0.52, 0.05, 11), (0.0, 0.05, 0), (0.3, 0.1, 3)],
)
def test_margin_to_cells_rounds_up(margin, resolution, expected):
    assert margin_to_cells(margin, resolution) == expected


def test_margin_to_cells_rejects_negative_margin():
    with pytest.raises(ValueError):
        margin_to_cells(-0.1, 0.05)


def test_margin_to_cells_rejects_non_positive_resolution():
    with pytest.raises(ValueError):
        margin_to_cells(0.5, 0.0)


def test_zero_radius_keeps_mask_unchanged():
    mask = single_cell_mask()
    assert np.array_equal(inflate_mask(mask, 0), mask)


def test_radius_one_gives_cross_shape():
    inflated = inflate_mask(single_cell_mask(), 1)
    assert inflated.sum() == 5
    assert inflated[3, 2] and inflated[3, 4] and inflated[2, 3] and inflated[4, 3]
    assert not inflated[2, 2]


def test_radius_two_gives_disk_of_thirteen_cells():
    assert inflate_mask(single_cell_mask(), 2).sum() == 13


def test_inflation_is_clipped_at_map_border():
    inflated = inflate_mask(single_cell_mask(size=5, row=0, col=0), 2)
    assert inflated[0, 2] and inflated[2, 0] and inflated[1, 1]
    assert not inflated[2, 2]
    assert inflated.sum() == 6


def test_empty_mask_stays_empty():
    mask = np.zeros((4, 4), dtype=bool)
    assert not inflate_mask(mask, 3).any()


def test_inflation_does_not_modify_source():
    mask = single_cell_mask()
    inflate_mask(mask, 2)
    assert mask.sum() == 1


def test_negative_radius_is_rejected():
    with pytest.raises(ValueError):
        inflate_mask(single_cell_mask(), -1)


@pytest.mark.parametrize("radius", [1, 3, 5])
def test_inflation_matches_brute_force_on_random_mask(radius):
    generator = np.random.default_rng(17)
    mask = generator.random((25, 31)) < 0.04
    assert np.array_equal(inflate_mask(mask, radius), brute_force_inflation(mask, radius))
