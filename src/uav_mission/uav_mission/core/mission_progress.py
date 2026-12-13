from dataclasses import dataclass
from enum import Enum
from typing import Optional, Sequence, Tuple

from .geometry import Point
from .waypoint_tracker import WaypointRecord, WaypointTracker


class HoldOutcome(Enum):
    NEXT_WAYPOINT = "next_waypoint"
    REAPPROACH = "reapproach"
    ROUTE_COMPLETE = "route_complete"


@dataclass(frozen=True)
class HoldResult:
    outcome: HoldOutcome
    error: float
    record: Optional[WaypointRecord]


class MissionProgress:
    def __init__(
        self,
        targets: Sequence[Point],
        tolerance: float,
        hold_duration: float,
        max_reapproach_attempts: int,
    ):
        if hold_duration < 0.0:
            raise ValueError("hold duration must not be negative")
        if max_reapproach_attempts < 0:
            raise ValueError("reapproach attempts must not be negative")
        self._waypoints = WaypointTracker(targets, tolerance)
        self._hold_duration = hold_duration
        self._max_reapproach_attempts = max_reapproach_attempts
        self._reapproach_attempts = 0
        self._hold_started_at: Optional[float] = None

    @property
    def targets(self) -> Tuple[Point, ...]:
        return self._waypoints.targets

    @property
    def tolerance(self) -> float:
        return self._waypoints.tolerance

    @property
    def current_index(self) -> int:
        return self._waypoints.current_index

    @property
    def current_target(self) -> Optional[Point]:
        return self._waypoints.current_target

    @property
    def is_complete(self) -> bool:
        return self._waypoints.is_complete

    @property
    def records(self) -> Tuple[WaypointRecord, ...]:
        return self._waypoints.records

    @property
    def is_holding(self) -> bool:
        return self._hold_started_at is not None

    def distance_to_target(self, position: Point) -> float:
        return self._waypoints.distance_to_current(position)

    def begin_hold(self, now: float) -> None:
        self._hold_started_at = now

    def hold_elapsed(self, now: float) -> bool:
        if self._hold_started_at is None:
            return False
        return now - self._hold_started_at >= self._hold_duration

    def conclude_hold(self, position: Point) -> HoldResult:
        self._hold_started_at = None
        error = self._waypoints.distance_to_current(position)
        within = error <= self._waypoints.tolerance
        if not within and self._reapproach_attempts < self._max_reapproach_attempts:
            self._reapproach_attempts += 1
            return HoldResult(HoldOutcome.REAPPROACH, error, None)
        record = self._waypoints.confirm_reached(position)
        self._reapproach_attempts = 0
        outcome = (
            HoldOutcome.ROUTE_COMPLETE
            if self._waypoints.is_complete
            else HoldOutcome.NEXT_WAYPOINT
        )
        return HoldResult(outcome, error, record)

    def all_within_tolerance(self) -> bool:
        return self.is_complete and all(record.within_tolerance for record in self.records)
