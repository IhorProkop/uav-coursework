from typing import Any, Dict, List, Optional

import numpy as np

from .geometry import Point
from .grid_map import OCCUPIED_VALUE, UNKNOWN_VALUE, FREE_VALUE
from .path_pipeline import PipelineSettings, PlannedPath
from .planning_grid import PlanningGrid


def plan_info_payload(
    planned: PlannedPath,
    settings: PipelineSettings,
    goal: Optional[Point],
    goal_stamp: Optional[List[int]],
    leg: Optional[int],
    replan_reason: Optional[str],
    start: Point,
    planning_time_ms: float,
    algorithm: str,
) -> Dict[str, Any]:
    return {
        "goal": goal,
        "goal_stamp": goal_stamp,
        "leg": leg,
        "is_replan": replan_reason is not None,
        "reason": replan_reason if replan_reason is not None else "new goal",
        "start": start,
        "planned_length_m": planned.length,
        "planning_time_ms": planning_time_ms,
        "search_time_ms": planned.search_time_ms,
        "expanded_cells": planned.expanded_cells,
        "orthogonal_moves": planned.orthogonal_moves,
        "diagonal_moves": planned.diagonal_moves,
        "turns": planned.turns,
        "smoothing_passes": planned.smoothing_passes,
        "grid_cells": len(planned.cells),
        "points": planned.points,
        "escaped_from_blocked_start": planned.escaped_from_blocked_start,
        "start_clearance_m": planned.start_clearance,
        "escape_length_m": planned.escape_length,
        "safety_margin_m": settings.safety_margin,
        "inflation_radius_m": settings.inflation_radius,
        "algorithm": algorithm,
    }


def margin_escape_event(info: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    if not info.get("escaped_from_blocked_start"):
        return None
    clearance = info.get("start_clearance_m")
    margin = info["safety_margin_m"]
    return {
        "source": "planner",
        "event": "safety_margin_escape",
        "leg": info.get("leg"),
        "start": info.get("start"),
        "escape_to": info["points"][1],
        "start_clearance_m": clearance,
        "escape_length_m": info.get("escape_length_m"),
        "safety_margin_m": margin,
        "inflation_radius_m": info.get("inflation_radius_m"),
        "inside_safety_margin": clearance is not None and clearance < margin,
    }


def escape_description(event: Dict[str, Any]) -> str:
    clearance = event.get("start_clearance_m")
    measured = "unknown" if clearance is None else f"{clearance:.2f} m"
    return (
        f"start clearance {measured}, safety margin {event['safety_margin_m']:.2f} m, "
        f"planning zone {event['inflation_radius_m']:.2f} m: moving "
        f"{event['escape_length_m']:.2f} m away from the obstacle before following the path"
    )


def occupancy_values(grid: PlanningGrid) -> List[int]:
    values = np.where(
        grid.blocked, OCCUPIED_VALUE, np.where(grid.unknown, UNKNOWN_VALUE, FREE_VALUE)
    )
    return values.astype(np.int8).ravel().tolist()
