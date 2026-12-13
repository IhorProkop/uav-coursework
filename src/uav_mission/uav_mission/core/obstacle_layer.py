import math
from typing import Dict, Iterable, Set, Tuple

import numpy as np

from .geometry import Point
from .grid_map import OCCUPIED_VALUE, GridMap

LayerCell = Tuple[int, int]


class ObstacleLayer:
    def __init__(self, resolution: float, min_hits: int):
        if resolution <= 0.0:
            raise ValueError("obstacle layer resolution must be positive")
        if min_hits < 1:
            raise ValueError("obstacle layer needs at least one hit per cell")
        self._resolution = resolution
        self._min_hits = min_hits
        self._hits: Dict[LayerCell, int] = {}

    @property
    def resolution(self) -> float:
        return self._resolution

    def _cell_of(self, point: Point) -> LayerCell:
        return math.floor(point[0] / self._resolution), math.floor(point[1] / self._resolution)

    def add_points(self, points: Iterable[Point]) -> None:
        for cell in {self._cell_of(point) for point in points}:
            self._hits[cell] = self._hits.get(cell, 0) + 1

    def confirmed_cells(self) -> Set[LayerCell]:
        return {cell for cell, hits in self._hits.items() if hits >= self._min_hits}

    def confirmed_points(self) -> Set[Point]:
        half = 0.5 * self._resolution
        return {
            (col * self._resolution + half, row * self._resolution + half)
            for col, row in self.confirmed_cells()
        }

    def clear(self) -> None:
        self._hits.clear()

    def merged_with(self, grid_map: GridMap) -> GridMap:
        data = np.array(grid_map.data, copy=True)
        merged = GridMap(
            data,
            grid_map.resolution,
            grid_map.origin_x,
            grid_map.origin_y,
            grid_map.occupied_threshold,
        )
        for point in self.confirmed_points():
            cell = merged.world_to_cell(point[0], point[1])
            if merged.contains_cell(cell):
                merged.data[cell] = OCCUPIED_VALUE
        return merged
