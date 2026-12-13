import math
from typing import List

import numpy as np

from .grid_map import Cell, GridMap
from .inflation import inflate_mask, margin_to_cells

BLOCKED_COST = math.inf
DEFAULT_UNKNOWN_COST_FACTOR = 3.0


class PlanningGrid:
    def __init__(
        self,
        grid_map: GridMap,
        blocked: np.ndarray,
        unknown: np.ndarray,
        unknown_cost_factor: float,
        allow_unknown: bool,
    ):
        self.grid_map = grid_map
        self.blocked = blocked
        self.unknown = unknown
        self.unknown_cost_factor = unknown_cost_factor
        self.allow_unknown = allow_unknown
        costs = np.ones(blocked.shape, dtype=float)
        costs[unknown] = unknown_cost_factor if allow_unknown else BLOCKED_COST
        costs[blocked] = BLOCKED_COST
        self.traversal_costs: List[float] = costs.ravel().tolist()

    @property
    def width(self) -> int:
        return self.grid_map.width

    @property
    def height(self) -> int:
        return self.grid_map.height

    def is_traversable(self, cell: Cell) -> bool:
        if not self.grid_map.contains_cell(cell):
            return False
        row, col = cell
        return self.traversal_costs[row * self.width + col] != BLOCKED_COST


def build_planning_grid(
    grid_map: GridMap,
    safety_margin: float,
    unknown_cost_factor: float = DEFAULT_UNKNOWN_COST_FACTOR,
    allow_unknown: bool = True,
) -> PlanningGrid:
    if unknown_cost_factor < 1.0:
        raise ValueError("unknown cell cost factor must not be less than 1")
    radius_cells = margin_to_cells(safety_margin, grid_map.resolution)
    blocked = inflate_mask(grid_map.occupied_mask(), radius_cells)
    unknown = grid_map.unknown_mask() & ~blocked
    return PlanningGrid(grid_map, blocked, unknown, unknown_cost_factor, allow_unknown)
