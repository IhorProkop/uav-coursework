import math
from dataclasses import dataclass
from enum import Enum
from typing import Optional

from .path_tracking import PathTracker
from .path_validation import first_blocked_segment
from .planning_grid import PlanningGrid


class PathProblem(Enum):
    BLOCKED = "blocked"
    OFF_PATH = "off_path"


@dataclass(frozen=True)
class ValidationSettings:
    skip_distance: float
    off_path_distance: float


def detect_path_problem(
    tracker: PathTracker, grid: PlanningGrid, settings: ValidationSettings
) -> Optional[PathProblem]:
    if tracker.cross_track_error > settings.off_path_distance:
        return PathProblem.OFF_PATH
    ahead = tracker.points_after(tracker.progress + settings.skip_distance)
    if len(ahead) >= 2 and first_blocked_segment(ahead, grid) is not None:
        return PathProblem.BLOCKED
    return None


class ReplanSchedule:
    def __init__(self, brake_duration: float, timeout: float, retry_period: float):
        if brake_duration < 0.0 or timeout <= 0.0 or retry_period <= 0.0:
            raise ValueError("replanning durations must be positive")
        self._brake_duration = brake_duration
        self._timeout = timeout
        self._retry_period = retry_period
        self._requested_at: Optional[float] = None
        self._next_attempt_at = math.inf

    @property
    def pending(self) -> bool:
        return self._requested_at is not None

    def request(self, now: float, brake: bool) -> bool:
        if self._requested_at is not None:
            return False
        self._requested_at = now
        self._next_attempt_at = now + (self._brake_duration if brake else 0.0)
        return True

    def is_due(self, now: float) -> bool:
        return self._requested_at is not None and now >= self._next_attempt_at

    def elapsed(self, now: float) -> float:
        if self._requested_at is None:
            return 0.0
        return now - self._requested_at

    def record_failure(self, now: float) -> bool:
        if self._requested_at is None:
            return False
        if self.elapsed(now) >= self._timeout:
            return True
        self._next_attempt_at = now + self._retry_period
        return False

    def record_success(self) -> None:
        self._requested_at = None
        self._next_attempt_at = math.inf

    def cancel(self) -> None:
        self.record_success()
