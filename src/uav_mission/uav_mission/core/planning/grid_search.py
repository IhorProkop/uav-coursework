import heapq
import math
import time
from typing import Dict, List, Tuple

from ..grid_map import Cell
from ..path_metrics import count_grid_moves
from ..planning_grid import BLOCKED_COST, PlanningGrid
from .heuristics import Heuristic
from .neighborhood import Neighborhood
from .planner import (
    CellOutsideMapError,
    GoalBlockedError,
    NoPathError,
    PathPlanner,
    PlanResult,
    StartBlockedError,
)


class BestFirstGridPlanner(PathPlanner):
    def __init__(
        self,
        name: str,
        neighborhood: Neighborhood,
        heuristic: Heuristic,
        heuristic_weight: float,
    ):
        if heuristic_weight < 0.0:
            raise ValueError("heuristic weight must not be negative")
        self._name = name
        self._neighborhood = neighborhood
        self._heuristic = heuristic
        self._heuristic_weight = heuristic_weight

    @property
    def name(self) -> str:
        return self._name

    @property
    def neighborhood(self) -> Neighborhood:
        return self._neighborhood

    @property
    def heuristic_weight(self) -> float:
        return self._heuristic_weight

    def plan(self, grid: PlanningGrid, start: Cell, goal: Cell) -> PlanResult:
        self._validate_endpoints(grid, start, goal)
        started_at = time.perf_counter()
        parents, expanded_cells, cost = self._search(grid, start, goal)
        cells = self._reconstruct(parents, grid.width, start, goal)
        planning_time_ms = (time.perf_counter() - started_at) * 1000.0
        orthogonal_moves, diagonal_moves = count_grid_moves(cells)
        return PlanResult(
            cells=cells,
            cost=cost,
            expanded_cells=expanded_cells,
            planning_time_ms=planning_time_ms,
            orthogonal_moves=orthogonal_moves,
            diagonal_moves=diagonal_moves,
        )

    @staticmethod
    def _validate_endpoints(grid: PlanningGrid, start: Cell, goal: Cell) -> None:
        if not grid.grid_map.contains_cell(start):
            raise CellOutsideMapError(f"start cell {start} is outside the map")
        if not grid.grid_map.contains_cell(goal):
            raise CellOutsideMapError(f"goal cell {goal} is outside the map")
        if not grid.is_traversable(start):
            raise StartBlockedError(f"start cell {start} is not traversable")
        if not grid.is_traversable(goal):
            raise GoalBlockedError(f"goal cell {goal} is not traversable")

    def _search(
        self, grid: PlanningGrid, start: Cell, goal: Cell
    ) -> Tuple[Dict[int, int], int, float]:
        width = grid.width
        height = grid.height
        costs = grid.traversal_costs
        heuristic = self._heuristic
        weight = self._heuristic_weight
        moves = [
            (move.d_row, move.d_col, move.cost, move.is_diagonal)
            for move in self._neighborhood.moves
        ]
        goal_row, goal_col = goal
        start_index = start[0] * width + start[1]
        goal_index = goal_row * width + goal_col

        best_cost: Dict[int, float] = {start_index: 0.0}
        parents: Dict[int, int] = {}
        closed = bytearray(width * height)
        start_estimate = heuristic(abs(start[0] - goal_row), abs(start[1] - goal_col))
        frontier: List[Tuple[float, float, int, int]] = [
            (weight * start_estimate, start_estimate, 0, start_index)
        ]
        pushed = 1
        expanded_cells = 0

        while frontier:
            current = heapq.heappop(frontier)[3]
            if closed[current]:
                continue
            closed[current] = 1
            expanded_cells += 1
            if current == goal_index:
                return parents, expanded_cells, best_cost[current]

            row, col = divmod(current, width)
            current_cost = best_cost[current]
            for d_row, d_col, step_cost, is_diagonal in moves:
                next_row = row + d_row
                next_col = col + d_col
                if next_row < 0 or next_row >= height or next_col < 0 or next_col >= width:
                    continue
                neighbor = next_row * width + next_col
                if closed[neighbor]:
                    continue
                cost_factor = costs[neighbor]
                if cost_factor == BLOCKED_COST:
                    continue
                if is_diagonal and (
                    costs[row * width + next_col] == BLOCKED_COST
                    or costs[next_row * width + col] == BLOCKED_COST
                ):
                    continue
                candidate_cost = current_cost + step_cost * cost_factor
                if candidate_cost >= best_cost.get(neighbor, math.inf):
                    continue
                best_cost[neighbor] = candidate_cost
                parents[neighbor] = current
                estimate = heuristic(abs(next_row - goal_row), abs(next_col - goal_col))
                heapq.heappush(
                    frontier,
                    (candidate_cost + weight * estimate, estimate, pushed, neighbor),
                )
                pushed += 1

        raise NoPathError(f"no path from {start} to {goal}")

    @staticmethod
    def _reconstruct(
        parents: Dict[int, int], width: int, start: Cell, goal: Cell
    ) -> Tuple[Cell, ...]:
        start_index = start[0] * width + start[1]
        current = goal[0] * width + goal[1]
        indices = [current]
        while current != start_index:
            current = parents[current]
            indices.append(current)
        indices.reverse()
        return tuple(divmod(index, width) for index in indices)
