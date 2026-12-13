from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Tuple

from ..grid_map import Cell
from ..planning_grid import PlanningGrid


class PlanningError(Exception):
    pass


class CellOutsideMapError(PlanningError):
    pass


class StartBlockedError(PlanningError):
    pass


class GoalBlockedError(PlanningError):
    pass


class NoPathError(PlanningError):
    pass


@dataclass(frozen=True)
class PlanResult:
    cells: Tuple[Cell, ...]
    cost: float
    expanded_cells: int
    planning_time_ms: float
    orthogonal_moves: int
    diagonal_moves: int


class PathPlanner(ABC):
    @property
    @abstractmethod
    def name(self) -> str:
        raise NotImplementedError

    @abstractmethod
    def plan(self, grid: PlanningGrid, start: Cell, goal: Cell) -> PlanResult:
        raise NotImplementedError
