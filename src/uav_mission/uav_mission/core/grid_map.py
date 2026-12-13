import math
from typing import Sequence, Tuple

import numpy as np

from .geometry import Point

FREE_VALUE = 0
OCCUPIED_VALUE = 100
UNKNOWN_VALUE = -1
DEFAULT_OCCUPIED_THRESHOLD = 65

Cell = Tuple[int, int]


class GridMapError(ValueError):
    pass


class GridMap:
    def __init__(
        self,
        data: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
        occupied_threshold: int = DEFAULT_OCCUPIED_THRESHOLD,
    ):
        values = np.asarray(data)
        if values.ndim != 2 or values.size == 0:
            raise GridMapError("map data must be a non-empty two-dimensional array")
        if resolution <= 0.0:
            raise GridMapError("map resolution must be positive")
        self.data = values.astype(np.int16)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.occupied_threshold = int(occupied_threshold)

    @classmethod
    def from_flat(
        cls,
        values: Sequence[int],
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        occupied_threshold: int = DEFAULT_OCCUPIED_THRESHOLD,
    ) -> "GridMap":
        if width <= 0 or height <= 0:
            raise GridMapError("map width and height must be positive")
        if len(values) != width * height:
            raise GridMapError("map data length does not match width * height")
        data = np.asarray(values, dtype=np.int16).reshape((height, width))
        return cls(data, resolution, origin_x, origin_y, occupied_threshold)

    @property
    def width(self) -> int:
        return int(self.data.shape[1])

    @property
    def height(self) -> int:
        return int(self.data.shape[0])

    def world_to_cell(self, x: float, y: float) -> Cell:
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def cell_to_world(self, cell: Cell) -> Point:
        row, col = cell
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def contains_cell(self, cell: Cell) -> bool:
        row, col = cell
        return 0 <= row < self.height and 0 <= col < self.width

    def contains_point(self, x: float, y: float) -> bool:
        return self.contains_cell(self.world_to_cell(x, y))

    def occupied_mask(self) -> np.ndarray:
        return self.data >= self.occupied_threshold

    def unknown_mask(self) -> np.ndarray:
        return self.data < 0
