import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Sequence, Tuple

from .geometry import normalize_angle
from .scan_analysis import min_range_in_sector, min_valid_range
from .velocity import Velocity


class SafetyLevel(Enum):
    OK = "ok"
    STOP = "stop"
    CRITICAL = "critical"


@dataclass(frozen=True)
class SafetyThresholds:
    stop_distance: float
    critical_distance: float
    sector_half_width: float
    moving_speed: float

    def __post_init__(self):
        if self.critical_distance <= 0.0:
            raise ValueError("critical distance must be positive")
        if self.stop_distance < self.critical_distance:
            raise ValueError("stop distance must not be below the critical distance")
        if not 0.0 < self.sector_half_width <= math.pi:
            raise ValueError("sector half width must be within (0, pi]")


@dataclass(frozen=True)
class ScanSample:
    ranges: Sequence[float]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float


@dataclass(frozen=True)
class SafetyAssessment:
    level: SafetyLevel
    reasons: Tuple[str, ...] = field(default_factory=tuple)
    min_range: Optional[float] = None
    min_range_ahead: Optional[float] = None


def motion_direction_in_body(velocity_in_map: Velocity, body_yaw: float) -> float:
    return normalize_angle(math.atan2(velocity_in_map[1], velocity_in_map[0]) - body_yaw)


def assess_safety(
    scan: Optional[ScanSample],
    commanded_velocity: Velocity,
    body_yaw: float,
    stale_sources: Sequence[str],
    thresholds: SafetyThresholds,
) -> SafetyAssessment:
    reasons = [f"no fresh data: {name}" for name in stale_sources]
    if scan is None:
        return SafetyAssessment(SafetyLevel.CRITICAL, tuple(reasons or ["no lidar data"]))
    closest = min_valid_range(scan.ranges, scan.range_min, scan.range_max)
    ahead = None
    if math.hypot(commanded_velocity[0], commanded_velocity[1]) >= thresholds.moving_speed:
        ahead = min_range_in_sector(
            scan.ranges,
            scan.angle_min,
            scan.angle_increment,
            scan.range_min,
            scan.range_max,
            motion_direction_in_body(commanded_velocity, body_yaw),
            thresholds.sector_half_width,
        )
    level = SafetyLevel.CRITICAL if reasons else SafetyLevel.OK
    if closest is not None and closest < thresholds.critical_distance:
        reasons.append(f"obstacle at {closest:.2f} m is closer than the critical distance")
        level = SafetyLevel.CRITICAL
    if level is SafetyLevel.OK and ahead is not None and ahead < thresholds.stop_distance:
        reasons.append(f"obstacle ahead at {ahead:.2f} m")
        level = SafetyLevel.STOP
    return SafetyAssessment(level, tuple(reasons), closest, ahead)
