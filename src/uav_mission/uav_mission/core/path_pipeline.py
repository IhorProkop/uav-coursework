import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

from .clearance import cells_by_distance, obstacle_clearance
from .geometry import Point, distance, polyline_length
from .grid_map import Cell, GridMap
from .inflation import margin_to_cells
from .path_metrics import count_turns
from .path_processing import (
    SmoothingMode,
    cells_to_points,
    remove_collinear_points,
    smooth_path,
    traversed_cells,
)
from .path_validation import first_blocked_segment
from .planning.planner import (
    CellOutsideMapError,
    PathPlanner,
    PlanningError,
    StartBlockedError,
)
from .planning_grid import (
    DEFAULT_UNKNOWN_COST_FACTOR,
    PlanningGrid,
    build_planning_grid,
)


class UnsafePathError(PlanningError):
    pass


@dataclass(frozen=True)
class PipelineSettings:
    safety_margin: float
    smoothing_mode: SmoothingMode = SmoothingMode.UNTIL_STABLE
    unknown_cost_factor: float = DEFAULT_UNKNOWN_COST_FACTOR
    allow_unknown: bool = True
    start_escape_distance: float = 0.5
    tracking_allowance: float = 0.0

    @property
    def inflation_radius(self) -> float:
        return self.safety_margin + self.tracking_allowance


@dataclass(frozen=True)
class PlannedPath:
    points: Tuple[Point, ...]
    cells: Tuple[Cell, ...]
    length: float
    turns: int
    smoothing_passes: int
    cost: float
    expanded_cells: int
    orthogonal_moves: int
    diagonal_moves: int
    search_time_ms: float
    total_time_ms: float
    escaped_from_blocked_start: bool
    start_clearance: Optional[float] = None
    escape_length: float = 0.0


class PathPlanningPipeline:
    def __init__(self, planner: PathPlanner, settings: PipelineSettings):
        self._planner = planner
        self._settings = settings

    @property
    def planner(self) -> PathPlanner:
        return self._planner

    @property
    def settings(self) -> PipelineSettings:
        return self._settings

    def build_grid(self, grid_map: GridMap, safety_margin: Optional[float] = None) -> PlanningGrid:
        margin = self._settings.inflation_radius if safety_margin is None else safety_margin
        return build_planning_grid(
            grid_map,
            margin,
            self._settings.unknown_cost_factor,
            self._settings.allow_unknown,
        )

    def plan(
        self,
        grid_map: GridMap,
        start: Point,
        goal: Point,
        grid: Optional[PlanningGrid] = None,
    ) -> PlannedPath:
        started_at = time.perf_counter()
        planning_grid = grid if grid is not None else self.build_grid(grid_map)
        start_cell = self._cell_inside_map(grid_map, start, "start")
        goal_cell = self._cell_inside_map(grid_map, goal, "goal")
        entry_cell = self._entry_cell(planning_grid, start, start_cell)
        escaped = entry_cell != start_cell

        search = self._planner.plan(planning_grid, entry_cell, goal_cell)
        points = self._anchor_endpoints(
            cells_to_points(grid_map, search.cells), start, goal, escaped
        )
        protected = 1 if escaped else 0
        smoothing = smooth_path(
            remove_collinear_points(points[protected:]),
            planning_grid,
            self._settings.smoothing_mode,
        )
        final_points = tuple(points[:protected]) + smoothing.points
        self._ensure_clear(final_points, planning_grid, protected)

        return PlannedPath(
            points=final_points,
            cells=search.cells,
            length=polyline_length(final_points),
            turns=count_turns(final_points),
            smoothing_passes=smoothing.passes,
            cost=search.cost,
            expanded_cells=search.expanded_cells,
            orthogonal_moves=search.orthogonal_moves,
            diagonal_moves=search.diagonal_moves,
            search_time_ms=search.planning_time_ms,
            total_time_ms=(time.perf_counter() - started_at) * 1000.0,
            escaped_from_blocked_start=escaped,
            start_clearance=obstacle_clearance(
                grid_map, start, self._settings.inflation_radius
            ),
            escape_length=distance(final_points[0], final_points[1]) if escaped else 0.0,
        )

    @staticmethod
    def _cell_inside_map(grid_map: GridMap, point: Point, label: str) -> Cell:
        cell = grid_map.world_to_cell(point[0], point[1])
        if not grid_map.contains_cell(cell):
            raise CellOutsideMapError(f"{label} point {point} is outside the map")
        return cell

    def _entry_cell(self, grid: PlanningGrid, start: Point, start_cell: Cell) -> Cell:
        if grid.is_traversable(start_cell):
            return start_cell
        grid_map = grid.grid_map
        search_radius = margin_to_cells(self._settings.start_escape_distance, grid_map.resolution)
        occupied = grid_map.occupied_mask()
        for candidate in cells_by_distance(start_cell, search_radius):
            if not grid.is_traversable(candidate):
                continue
            crossed = traversed_cells(grid_map, start, grid_map.cell_to_world(candidate))
            if not any(grid_map.contains_cell(cell) and occupied[cell] for cell in crossed):
                return candidate
        raise StartBlockedError(
            f"start cell {start_cell} is blocked and no free cell was found "
            f"within {self._settings.start_escape_distance} m"
        )

    @staticmethod
    def _anchor_endpoints(
        points: List[Point], start: Point, goal: Point, escaped: bool
    ) -> List[Point]:
        anchored = list(points)
        if escaped:
            anchored.insert(0, start)
        else:
            anchored[0] = start
        if len(anchored) == 1:
            anchored.append(goal)
        else:
            anchored[-1] = goal
        return anchored

    @staticmethod
    def _ensure_clear(points: Tuple[Point, ...], grid: PlanningGrid, first_segment: int) -> None:
        blocked_segment = first_blocked_segment(points, grid, first_segment)
        if blocked_segment is not None:
            raise UnsafePathError(
                f"planned path segment {blocked_segment} violates the safety margin"
            )
