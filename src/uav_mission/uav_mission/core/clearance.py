import math
from typing import List, Optional

import numpy as np

from .geometry import Point
from .grid_map import Cell, GridMap


def obstacle_clearance(grid_map: GridMap, point: Point, search_distance: float) -> Optional[float]:
    if search_distance <= 0.0:
        raise ValueError("clearance search distance must be positive")
    resolution = grid_map.resolution
    radius = int(math.ceil(search_distance / resolution)) + 1
    row, col = grid_map.world_to_cell(point[0], point[1])
    first_row, last_row = max(row - radius, 0), min(row + radius, grid_map.height - 1)
    first_col, last_col = max(col - radius, 0), min(col + radius, grid_map.width - 1)
    if first_row > last_row or first_col > last_col:
        return None
    window = grid_map.occupied_mask()[first_row:last_row + 1, first_col:last_col + 1]
    rows, cols = np.nonzero(window)
    if rows.size == 0:
        return None
    left = grid_map.origin_x + (cols + first_col) * resolution
    bottom = grid_map.origin_y + (rows + first_row) * resolution
    dx = np.maximum(np.maximum(left - point[0], point[0] - (left + resolution)), 0.0)
    dy = np.maximum(np.maximum(bottom - point[1], point[1] - (bottom + resolution)), 0.0)
    nearest = float(np.min(np.hypot(dx, dy)))
    return nearest if nearest <= search_distance else None


def cells_by_distance(cell: Cell, max_distance_cells: int) -> List[Cell]:
    row, col = cell
    candidates = []
    for candidate_row in range(row - max_distance_cells, row + max_distance_cells + 1):
        for candidate_col in range(col - max_distance_cells, col + max_distance_cells + 1):
            offset = math.hypot(candidate_row - row, candidate_col - col)
            if offset <= max_distance_cells:
                candidates.append((offset, candidate_row, candidate_col))
    candidates.sort()
    return [(candidate_row, candidate_col) for _, candidate_row, candidate_col in candidates]
