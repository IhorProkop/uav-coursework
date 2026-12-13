import math

import pytest

from uav_mission.core.planning.heuristics import (
    diagonal,
    euclidean,
    heuristic_by_name,
    manhattan,
    zero,
)
from uav_mission.core.planning.neighborhood import (
    EIGHT_CONNECTED,
    FOUR_CONNECTED,
    neighborhood_for,
)


def test_manhattan_sums_axis_distances():
    assert manhattan(3, 4) == 7.0


def test_diagonal_combines_diagonal_and_straight_steps():
    assert diagonal(3, 5) == pytest.approx(3.0 * math.sqrt(2.0) + 2.0)


def test_diagonal_is_symmetric():
    assert diagonal(2, 7) == pytest.approx(diagonal(7, 2))


def test_euclidean_is_straight_line_distance():
    assert euclidean(3, 4) == pytest.approx(5.0)


def test_zero_heuristic_ignores_distance():
    assert zero(10, 20) == 0.0


@pytest.mark.parametrize("d_row, d_col", [(0, 0), (1, 0), (4, 4), (2, 9)])
def test_heuristics_are_ordered_by_tightness(d_row, d_col):
    assert euclidean(d_row, d_col) <= diagonal(d_row, d_col) + 1e-12
    assert diagonal(d_row, d_col) <= manhattan(d_row, d_col) + 1e-12


@pytest.mark.parametrize(
    "name, function",
    [("manhattan", manhattan), ("diagonal", diagonal), ("euclidean", euclidean), ("none", zero)],
)
def test_heuristic_lookup_by_name(name, function):
    assert heuristic_by_name(name) is function


def test_unknown_heuristic_name_is_rejected():
    with pytest.raises(ValueError):
        heuristic_by_name("chebyshev")


def test_four_connected_neighborhood_has_only_unit_orthogonal_moves():
    assert len(FOUR_CONNECTED.moves) == 4
    assert all(not move.is_diagonal and move.cost == 1.0 for move in FOUR_CONNECTED.moves)


def test_eight_connected_neighborhood_adds_diagonal_moves():
    diagonal_moves = [move for move in EIGHT_CONNECTED.moves if move.is_diagonal]
    assert len(EIGHT_CONNECTED.moves) == 8
    assert len(diagonal_moves) == 4
    assert all(move.cost == pytest.approx(math.sqrt(2.0)) for move in diagonal_moves)


def test_neighborhood_moves_are_unique():
    offsets = {(move.d_row, move.d_col) for move in EIGHT_CONNECTED.moves}
    assert len(offsets) == 8
    assert (0, 0) not in offsets


def test_neighborhood_lookup_by_connectivity():
    assert neighborhood_for(4) is FOUR_CONNECTED
    assert neighborhood_for(8) is EIGHT_CONNECTED


def test_unsupported_connectivity_is_rejected():
    with pytest.raises(ValueError):
        neighborhood_for(6)
