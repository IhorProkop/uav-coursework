import math
from dataclasses import dataclass
from typing import Optional, Tuple

from .geometry import Point, distance

Velocity = Tuple[float, float]


@dataclass(frozen=True)
class SpeedProfile:
    max_speed: float
    min_speed: float
    approach_gain: float

    def __post_init__(self):
        if self.max_speed <= 0.0:
            raise ValueError("maximum speed must be positive")
        if self.min_speed < 0.0 or self.min_speed > self.max_speed:
            raise ValueError("minimum speed must be within [0, maximum speed]")
        if self.approach_gain <= 0.0:
            raise ValueError("approach gain must be positive")

    def speed_for_distance(self, remaining_distance: float) -> float:
        if remaining_distance <= 0.0:
            return 0.0
        desired = self.approach_gain * remaining_distance
        return max(self.min_speed, min(self.max_speed, desired))


def velocity_towards(position: Point, target: Point, speed: float) -> Velocity:
    separation = distance(position, target)
    if separation == 0.0 or speed <= 0.0:
        return 0.0, 0.0
    scale = speed / separation
    return (target[0] - position[0]) * scale, (target[1] - position[1]) * scale


def limit_velocity_change(
    previous: Velocity, desired: Velocity, max_acceleration: float, time_step: float
) -> Velocity:
    if max_acceleration <= 0.0 or time_step <= 0.0:
        return desired
    change_x = desired[0] - previous[0]
    change_y = desired[1] - previous[1]
    change = math.hypot(change_x, change_y)
    allowed = max_acceleration * time_step
    if change <= allowed:
        return desired
    scale = allowed / change
    return previous[0] + change_x * scale, previous[1] + change_y * scale


def speed_of(velocity: Velocity) -> float:
    return math.hypot(velocity[0], velocity[1])


def altitude_hold_speed(
    height: Optional[float], target: float, gain: float, max_vertical_speed: float
) -> float:
    if height is None:
        return 0.0
    error = target - height
    return max(-max_vertical_speed, min(max_vertical_speed, gain * error))
