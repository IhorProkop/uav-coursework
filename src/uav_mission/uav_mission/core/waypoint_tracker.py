from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from .geometry import Point, distance


class RouteCompletedError(RuntimeError):
    pass


@dataclass(frozen=True)
class WaypointRecord:
    index: int
    target: Point
    actual: Point
    error: float
    within_tolerance: bool


def position_error(actual: Point, target: Point) -> float:
    return distance(actual, target)


class WaypointTracker:
    def __init__(self, targets: Sequence[Point], tolerance: float):
        if not targets:
            raise ValueError("at least one target is required")
        if tolerance <= 0.0:
            raise ValueError("waypoint tolerance must be positive")
        self._targets: Tuple[Point, ...] = tuple(targets)
        self._tolerance = tolerance
        self._current_index = 0
        self._records: List[WaypointRecord] = []

    @property
    def tolerance(self) -> float:
        return self._tolerance

    @property
    def targets(self) -> Tuple[Point, ...]:
        return self._targets

    @property
    def current_index(self) -> int:
        return self._current_index

    @property
    def is_complete(self) -> bool:
        return self._current_index >= len(self._targets)

    @property
    def current_target(self) -> Optional[Point]:
        if self.is_complete:
            return None
        return self._targets[self._current_index]

    @property
    def records(self) -> Tuple[WaypointRecord, ...]:
        return tuple(self._records)

    def distance_to_current(self, position: Point) -> float:
        return position_error(position, self._require_target())

    def is_reached(self, position: Point) -> bool:
        return self.distance_to_current(position) <= self._tolerance

    def confirm_reached(self, position: Point) -> WaypointRecord:
        target = self._require_target()
        error = position_error(position, target)
        record = WaypointRecord(
            index=self._current_index,
            target=target,
            actual=position,
            error=error,
            within_tolerance=error <= self._tolerance,
        )
        self._records.append(record)
        self._current_index += 1
        return record

    def _require_target(self) -> Point:
        target = self.current_target
        if target is None:
            raise RouteCompletedError("all waypoints have already been reached")
        return target
