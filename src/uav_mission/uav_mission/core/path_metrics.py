import math
from typing import Sequence, Tuple

from .geometry import Point, distance, heading, normalize_angle
from .grid_map import Cell

DEFAULT_TURN_THRESHOLD = math.radians(1.0)


def count_grid_moves(cells: Sequence[Cell]) -> Tuple[int, int]:
    orthogonal_moves = 0
    diagonal_moves = 0
    for previous, current in zip(cells, cells[1:]):
        if previous[0] != current[0] and previous[1] != current[1]:
            diagonal_moves += 1
        else:
            orthogonal_moves += 1
    return orthogonal_moves, diagonal_moves


def count_turns(points: Sequence[Point], threshold: float = DEFAULT_TURN_THRESHOLD) -> int:
    headings = [
        heading(start, end)
        for start, end in zip(points, points[1:])
        if distance(start, end) > 0.0
    ]
    return sum(
        1
        for previous, current in zip(headings, headings[1:])
        if abs(normalize_angle(current - previous)) > threshold
    )
