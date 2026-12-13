from dataclasses import asdict, dataclass
from typing import Any, Dict, List, Optional

from .geometry import Point, distance
from .waypoint_tracker import WaypointRecord


@dataclass(frozen=True)
class PlanRecord:
    leg_index: int
    is_replan: bool
    planned_length_m: float
    planning_time_ms: float
    expanded_cells: int
    orthogonal_moves: int
    diagonal_moves: int
    turns: int


class MissionMetrics:
    def __init__(
        self,
        studied_parameter: str = "",
        parameter_value: str = "",
        distance_deadband: float = 0.005,
    ):
        self._studied_parameter = studied_parameter
        self._parameter_value = parameter_value
        self._distance_deadband = distance_deadband
        self._plans: List[PlanRecord] = []
        self._waypoints: List[WaypointRecord] = []
        self._travelled_distance = 0.0
        self._last_position: Optional[Point] = None
        self._min_obstacle_distance: Optional[float] = None
        self._takeoff_started_at: Optional[float] = None
        self._landing_completed_at: Optional[float] = None
        self._success = False
        self._finish_reason = ""

    def record_plan(self, record: PlanRecord) -> None:
        self._plans.append(record)

    def record_waypoint(self, record: WaypointRecord) -> None:
        self._waypoints.append(record)

    def record_position(self, position: Point) -> None:
        if self._last_position is None:
            self._last_position = position
            return
        step = distance(self._last_position, position)
        if step >= self._distance_deadband:
            self._travelled_distance += step
            self._last_position = position

    def record_obstacle_distance(self, value: float) -> None:
        if self._min_obstacle_distance is None or value < self._min_obstacle_distance:
            self._min_obstacle_distance = value

    def mark_takeoff_started(self, timestamp: float) -> None:
        self._takeoff_started_at = timestamp

    def mark_landing_completed(self, timestamp: float) -> None:
        self._landing_completed_at = timestamp

    def finish(self, success: bool, reason: str) -> None:
        self._success = success
        self._finish_reason = reason

    @property
    def replans(self) -> int:
        return sum(1 for plan in self._plans if plan.is_replan)

    @property
    def travelled_distance(self) -> float:
        return self._travelled_distance

    @property
    def min_obstacle_distance(self) -> Optional[float]:
        return self._min_obstacle_distance

    def mission_duration(self) -> Optional[float]:
        if self._takeoff_started_at is None or self._landing_completed_at is None:
            return None
        return self._landing_completed_at - self._takeoff_started_at

    def summary(self) -> Dict[str, Any]:
        initial_plans = [plan for plan in self._plans if not plan.is_replan]
        planning_times = [plan.planning_time_ms for plan in self._plans]
        errors = [record.error for record in self._waypoints]
        return {
            "studied_parameter": self._studied_parameter,
            "parameter_value": self._parameter_value,
            "planned_path_length_m": sum(plan.planned_length_m for plan in initial_plans),
            "travelled_distance_m": self._travelled_distance,
            "planning_time_mean_ms": _mean(planning_times),
            "planning_time_max_ms": max(planning_times) if planning_times else None,
            "expanded_cells": sum(plan.expanded_cells for plan in self._plans),
            "replans": self.replans,
            "orthogonal_moves": sum(plan.orthogonal_moves for plan in initial_plans),
            "diagonal_moves": sum(plan.diagonal_moves for plan in initial_plans),
            "turns": sum(plan.turns for plan in initial_plans),
            "mission_duration_s": self.mission_duration(),
            "min_obstacle_distance_m": self._min_obstacle_distance,
            "waypoint_errors_m": errors,
            "waypoint_error_mean_m": _mean(errors),
            "waypoint_error_max_m": max(errors) if errors else None,
            "waypoints_reached": len(self._waypoints),
            "success": self._success,
            "finish_reason": self._finish_reason,
            "plans": [asdict(plan) for plan in self._plans],
        }


def _mean(values: List[float]) -> Optional[float]:
    return sum(values) / len(values) if values else None
