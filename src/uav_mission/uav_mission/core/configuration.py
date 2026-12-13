from dataclasses import dataclass
from typing import Optional

from .follower_control import FollowerSettings
from .limits import (
    validated_safety_margin,
    validated_speed_limit,
    validated_tracking_allowance,
    validated_waypoint_tolerance,
)
from .path_pipeline import PathPlanningPipeline, PipelineSettings
from .path_processing import smoothing_mode_by_name
from .planning import PlannerSettings, create_planner
from .velocity import SpeedProfile


@dataclass(frozen=True)
class PlanningParameters:
    algorithm: str
    heuristic: str
    connectivity: int
    heuristic_weight: float
    safety_margin: float
    smoothing: str
    unknown_cost_factor: float
    allow_unknown: bool
    start_escape_distance: float
    tracking_allowance: float = 0.0


@dataclass(frozen=True)
class MotionParameters:
    speed_limit: float
    min_speed: float
    approach_gain: float
    corner_speed: float
    corner_gain: float
    max_acceleration: float
    lookahead_distance: float
    search_window: float
    waypoint_tolerance: float
    corner_lookahead_distance: Optional[float] = None


def build_pipeline(parameters: PlanningParameters) -> PathPlanningPipeline:
    planner = create_planner(
        PlannerSettings(
            parameters.algorithm,
            parameters.heuristic,
            int(parameters.connectivity),
            float(parameters.heuristic_weight),
        )
    )
    settings = PipelineSettings(
        safety_margin=validated_safety_margin(parameters.safety_margin),
        tracking_allowance=validated_tracking_allowance(parameters.tracking_allowance),
        smoothing_mode=smoothing_mode_by_name(parameters.smoothing),
        unknown_cost_factor=float(parameters.unknown_cost_factor),
        allow_unknown=bool(parameters.allow_unknown),
        start_escape_distance=float(parameters.start_escape_distance),
    )
    return PathPlanningPipeline(planner, settings)


def build_follower_settings(parameters: MotionParameters) -> FollowerSettings:
    speed_limit = validated_speed_limit(parameters.speed_limit)
    corner_speed = min(parameters.corner_speed, speed_limit)
    return FollowerSettings(
        lookahead_distance=parameters.lookahead_distance,
        search_window=parameters.search_window,
        goal_speed=SpeedProfile(speed_limit, parameters.min_speed, parameters.approach_gain),
        corner_speed=SpeedProfile(speed_limit, corner_speed, parameters.corner_gain),
        max_acceleration=parameters.max_acceleration,
        arrival_tolerance=validated_waypoint_tolerance(parameters.waypoint_tolerance),
        corner_lookahead_distance=parameters.corner_lookahead_distance,
    )
