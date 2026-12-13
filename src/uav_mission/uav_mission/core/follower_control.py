import math
from dataclasses import dataclass
from typing import Optional, Sequence

from .geometry import Point, distance
from .path_tracking import PathTracker
from .velocity import SpeedProfile, Velocity, limit_velocity_change, velocity_towards

STOPPED: Velocity = (0.0, 0.0)
MIN_CORNER_DISTANCE = 1e-6


@dataclass(frozen=True)
class FollowerSettings:
    lookahead_distance: float
    search_window: float
    goal_speed: SpeedProfile
    corner_speed: SpeedProfile
    max_acceleration: float
    arrival_tolerance: float
    corner_lookahead_distance: Optional[float] = None

    def __post_init__(self):
        if self.arrival_tolerance <= 0.0:
            raise ValueError("arrival tolerance must be positive")
        corner = self.corner_lookahead_distance
        if corner is not None and not 0.0 < corner <= self.lookahead_distance:
            raise ValueError("corner lookahead must be within (0, lookahead distance]")

    def lookahead_for_corner(self, corner_distance: float) -> float:
        corner = self.corner_lookahead_distance
        if corner is None or not math.isfinite(corner_distance):
            return self.lookahead_distance
        return min(self.lookahead_distance, max(corner_distance, corner))


@dataclass(frozen=True)
class FollowerCommand:
    velocity: Velocity
    speed: float
    distance_to_goal: float
    remaining_length: float
    cross_track_error: float
    arrived: bool


class FollowerController:
    def __init__(self, settings: FollowerSettings):
        self._settings = settings
        self._tracker: Optional[PathTracker] = None
        self._last_velocity: Velocity = STOPPED

    @property
    def has_path(self) -> bool:
        return self._tracker is not None

    @property
    def goal(self) -> Optional[Point]:
        if self._tracker is None:
            return None
        return self._tracker.points[-1]

    def set_path(self, points: Sequence[Point]) -> None:
        self._tracker = PathTracker(
            points, self._settings.lookahead_distance, self._settings.search_window
        )

    def clear_path(self) -> None:
        self._tracker = None
        self._last_velocity = STOPPED

    def hold(self) -> None:
        self._last_velocity = STOPPED

    def step(self, position: Point, time_step: float) -> FollowerCommand:
        if self._tracker is None:
            self._last_velocity = STOPPED
            return FollowerCommand(STOPPED, 0.0, math.inf, 0.0, 0.0, False)
        tracker = self._tracker
        tracker.update(position)
        goal = tracker.points[-1]
        to_goal = distance(position, goal)
        if to_goal <= self._settings.arrival_tolerance:
            self._last_velocity = STOPPED
            return FollowerCommand(
                STOPPED, 0.0, to_goal, tracker.remaining_length, tracker.cross_track_error, True
            )
        speed = self._settings.goal_speed.speed_for_distance(
            max(tracker.remaining_length, to_goal)
        )
        corner_distance = tracker.distance_to_next_corner()
        if math.isfinite(corner_distance):
            speed = min(
                speed,
                self._settings.corner_speed.speed_for_distance(
                    max(corner_distance, MIN_CORNER_DISTANCE)
                ),
            )
        target = tracker.target_point(self._settings.lookahead_for_corner(corner_distance))
        desired = velocity_towards(position, target, speed)
        velocity = limit_velocity_change(
            self._last_velocity, desired, self._settings.max_acceleration, time_step
        )
        self._last_velocity = velocity
        return FollowerCommand(
            velocity,
            math.hypot(velocity[0], velocity[1]),
            to_goal,
            tracker.remaining_length,
            tracker.cross_track_error,
            False,
        )
