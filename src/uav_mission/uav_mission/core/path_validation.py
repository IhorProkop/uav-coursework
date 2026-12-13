from typing import Optional, Sequence

from .geometry import Point
from .path_processing import segment_is_clear
from .planning_grid import PlanningGrid


def first_blocked_segment(
    points: Sequence[Point], grid: PlanningGrid, first_segment: int = 0
) -> Optional[int]:
    for index in range(max(first_segment, 0), len(points) - 1):
        if not segment_is_clear(grid, points[index], points[index + 1]):
            return index
    return None


def path_is_clear(points: Sequence[Point], grid: PlanningGrid, first_segment: int = 0) -> bool:
    return first_blocked_segment(points, grid, first_segment) is None
