import math
from dataclasses import dataclass
from enum import Enum
from typing import Iterator, List, Sequence, Tuple

from .geometry import Point
from .grid_map import Cell, GridMap
from .planning_grid import PlanningGrid

COLLINEARITY_TOLERANCE = 1e-9
CROSSING_TOLERANCE = 1e-12


class SmoothingMode(Enum):
    OFF = "off"
    SINGLE_PASS = "single_pass"
    UNTIL_STABLE = "until_stable"


@dataclass(frozen=True)
class SmoothingResult:
    points: Tuple[Point, ...]
    passes: int


def smoothing_mode_by_name(name: str) -> SmoothingMode:
    try:
        return SmoothingMode(name)
    except ValueError:
        allowed = [mode.value for mode in SmoothingMode]
        raise ValueError(f"unknown smoothing mode '{name}', expected one of {allowed}") from None


def cells_to_points(grid_map: GridMap, cells: Sequence[Cell]) -> List[Point]:
    return [grid_map.cell_to_world(cell) for cell in cells]


def remove_collinear_points(
    points: Sequence[Point], tolerance: float = COLLINEARITY_TOLERANCE
) -> List[Point]:
    if len(points) < 3:
        return list(points)
    kept = [points[0]]
    for current, following in zip(points[1:], points[2:]):
        previous = kept[-1]
        cross = (current[0] - previous[0]) * (following[1] - current[1]) - (
            current[1] - previous[1]
        ) * (following[0] - current[0])
        dot = (current[0] - previous[0]) * (following[0] - current[0]) + (
            current[1] - previous[1]
        ) * (following[1] - current[1])
        if abs(cross) > tolerance or dot < 0.0:
            kept.append(current)
    kept.append(points[-1])
    return kept


def _first_crossing(position: float, cell_index: int, delta: float) -> float:
    if delta > 0.0:
        return (cell_index + 1 - position) / delta
    if delta < 0.0:
        return (cell_index - position) / delta
    return math.inf


def _direction(delta: float) -> int:
    if delta > 0.0:
        return 1
    if delta < 0.0:
        return -1
    return 0


def traversed_cells(grid_map: GridMap, start: Point, end: Point) -> Iterator[Cell]:
    resolution = grid_map.resolution
    start_x = (start[0] - grid_map.origin_x) / resolution
    start_y = (start[1] - grid_map.origin_y) / resolution
    end_x = (end[0] - grid_map.origin_x) / resolution
    end_y = (end[1] - grid_map.origin_y) / resolution

    col = math.floor(start_x)
    row = math.floor(start_y)
    delta_x = end_x - start_x
    delta_y = end_y - start_y
    step_col = _direction(delta_x)
    step_row = _direction(delta_y)
    cols_left = abs(math.floor(end_x) - col)
    rows_left = abs(math.floor(end_y) - row)
    next_x = _first_crossing(start_x, col, delta_x)
    next_y = _first_crossing(start_y, row, delta_y)
    cross_x = abs(1.0 / delta_x) if delta_x != 0.0 else math.inf
    cross_y = abs(1.0 / delta_y) if delta_y != 0.0 else math.inf

    yield row, col
    while cols_left > 0 or rows_left > 0:
        col_first = cols_left > 0 and (rows_left == 0 or next_x < next_y - CROSSING_TOLERANCE)
        row_first = rows_left > 0 and (cols_left == 0 or next_y < next_x - CROSSING_TOLERANCE)
        if col_first:
            col += step_col
            next_x += cross_x
            cols_left -= 1
        elif row_first:
            row += step_row
            next_y += cross_y
            rows_left -= 1
        else:
            yield row, col + step_col
            yield row + step_row, col
            col += step_col
            row += step_row
            next_x += cross_x
            next_y += cross_y
            cols_left -= 1
            rows_left -= 1
        yield row, col


def segment_is_clear(grid: PlanningGrid, start: Point, end: Point) -> bool:
    return all(grid.is_traversable(cell) for cell in traversed_cells(grid.grid_map, start, end))


def shortcut_pass(points: Sequence[Point], grid: PlanningGrid) -> List[Point]:
    if len(points) < 3:
        return list(points)
    shortened = [points[0]]
    index = 0
    last_index = len(points) - 1
    while index < last_index:
        skipping = index + 2
        if skipping <= last_index and segment_is_clear(grid, points[index], points[skipping]):
            index = skipping
        else:
            index += 1
        shortened.append(points[index])
    return shortened


def smooth_path(
    points: Sequence[Point], grid: PlanningGrid, mode: SmoothingMode
) -> SmoothingResult:
    current = list(points)
    if mode is SmoothingMode.OFF:
        return SmoothingResult(tuple(current), 0)
    passes = 0
    while True:
        shortened = shortcut_pass(current, grid)
        passes += 1
        changed = len(shortened) != len(current)
        current = shortened
        if mode is SmoothingMode.SINGLE_PASS or not changed:
            return SmoothingResult(tuple(current), passes)
