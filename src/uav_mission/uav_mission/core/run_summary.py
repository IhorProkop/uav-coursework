import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from .geometry import Point
from .metrics import PlanRecord
from .waypoint_tracker import WaypointRecord

STOP_STATES = frozenset(
    {"landing", "waiting_for_landing", "failsafe_landing", "finished", "failed"}
)
FAULT_EVENTS = ("obstacle_spawned", "sensor_gate_closed")
EXPECT_MISSION_SUCCESS = "mission_success"
EXPECT_SAFE_ABORT = "safe_abort"
EXPECTATIONS = (EXPECT_MISSION_SUCCESS, EXPECT_SAFE_ABORT)
COMMAND_EPSILON = 1e-3


def plan_record_from_payload(payload: Mapping[str, Any]) -> PlanRecord:
    return PlanRecord(
        leg_index=int(payload.get("leg") or 0),
        is_replan=bool(payload.get("is_replan")),
        planned_length_m=float(payload["planned_length_m"]),
        planning_time_ms=float(payload["planning_time_ms"]),
        expanded_cells=int(payload["expanded_cells"]),
        orthogonal_moves=int(payload["orthogonal_moves"]),
        diagonal_moves=int(payload["diagonal_moves"]),
        turns=int(payload["turns"]),
    )


def waypoint_record_from_payload(payload: Mapping[str, Any]) -> Optional[WaypointRecord]:
    if "index" not in payload:
        return None
    return WaypointRecord(
        index=int(payload["index"]),
        target=tuple(payload["target"]),
        actual=tuple(payload["actual"]),
        error=float(payload["error"]),
        within_tolerance=bool(payload["within_tolerance"]),
    )


def mission_success(
    final_state: Optional[str],
    waypoint_payloads: Sequence[Mapping[str, Any]],
    legs: int,
    flight_performed: bool,
) -> bool:
    if not flight_performed:
        return final_state == "finished"
    recorded = [item for item in waypoint_payloads if "index" in item]
    return (
        final_state == "finished"
        and len(recorded) == legs
        and all(item.get("within_tolerance") for item in recorded)
    )


def flight_performed(events: Iterable[Mapping[str, Any]]) -> bool:
    return any(event.get("event") == "takeoff_accepted" for event in events)


def safety_stop_count(events: Iterable[Mapping[str, Any]]) -> int:
    return sum(
        1
        for event in events
        if event.get("event") == "safety_level_changed" and event.get("level") == "stop"
    )


def obstacle_boxes(obstacles: Iterable[Mapping[str, Any]]) -> List[Tuple[Point, Point]]:
    boxes = []
    for item in obstacles:
        center = item.get("center_map")
        size = item.get("size")
        if center and size:
            boxes.append((tuple(center), (size[0], size[1])))
    return boxes


class CommandLog:
    def __init__(self):
        self._stop_state: Optional[str] = None
        self._stop_at: Optional[float] = None
        self._total = 0
        self._after_stop = 0
        self._horizontal_after_stop = 0
        self._last_at: Optional[float] = None
        self._last_horizontal_at: Optional[float] = None

    def on_state(self, state: Optional[str], now: float) -> None:
        if self._stop_at is None and state in STOP_STATES:
            self._stop_state = state
            self._stop_at = now

    def on_command(self, velocity: Sequence[float], now: float) -> None:
        self._total += 1
        self._last_at = now
        horizontal = math.hypot(velocity[0], velocity[1]) > COMMAND_EPSILON
        if horizontal:
            self._last_horizontal_at = now
        if self._stop_at is not None:
            self._after_stop += 1
            if horizontal:
                self._horizontal_after_stop += 1

    def summary(self) -> Dict[str, Any]:
        return {
            "stop_state": self._stop_state,
            "stop_state_entered_s": self._stop_at,
            "commands_total": self._total,
            "commands_after_stop": self._after_stop,
            "horizontal_commands_after_stop": self._horizontal_after_stop,
            "last_command_s": self._last_at,
            "last_horizontal_command_s": self._last_horizontal_at,
        }


def _first(events: Sequence[Mapping[str, Any]], predicate) -> Optional[Mapping[str, Any]]:
    return next((event for event in events if predicate(event)), None)


def _time_of(event: Optional[Mapping[str, Any]]) -> Optional[float]:
    return None if event is None else event.get("time_s")


def _state_entered(events, state: str) -> Optional[Mapping[str, Any]]:
    return _first(
        events, lambda event: event.get("event") == "state_changed" and event.get("state") == state
    )


def _events_since(events: Sequence[Mapping[str, Any]], since: Optional[float]):
    if since is None:
        return list(events)
    return [event for event in events if (event.get("time_s") or 0.0) >= since]


def safety_outcome(events: Sequence[Mapping[str, Any]]) -> Dict[str, Any]:
    fault = _first(events, lambda event: event.get("event") in FAULT_EVENTS)
    takeoff = _first(events, lambda event: event.get("event") == "takeoff_accepted")
    since = _time_of(fault) if fault is not None else _time_of(takeoff)
    events = _events_since(events, since)
    blocked = _first(
        events,
        lambda event: event.get("source") == "planner"
        and event.get("event") in ("path_blocked", "replanning"),
    )
    no_path = _first(
        events, lambda event: event.get("source") == "planner" and event.get("event") == "no_path"
    )
    critical = _first(
        events,
        lambda event: event.get("event") == "safety_level_changed"
        and event.get("level") == "critical",
    )
    failsafe = _state_entered(events, "failsafe_landing")
    failed = _state_entered(events, "failed")
    landed = _first(events, lambda event: event.get("event") == "landing_completed")
    escapes = [event for event in events if event.get("event") == "safety_margin_escape"]
    fault_at = _time_of(fault)
    failsafe_at = _time_of(failsafe)
    return {
        "fault_event": None if fault is None else fault.get("event"),
        "fault_at_s": fault_at,
        "path_blocked_at_s": _time_of(blocked),
        "no_path_at_s": _time_of(no_path),
        "no_path_reason": None if no_path is None else no_path.get("reason"),
        "critical_at_s": _time_of(critical),
        "critical_reasons": None if critical is None else critical.get("reasons"),
        "failsafe_at_s": failsafe_at,
        "failsafe_reason": None if failsafe is None else failsafe.get("reason"),
        "failed_at_s": _time_of(failed),
        "landing_completed_at_s": _time_of(landed),
        "fault_to_failsafe_s": (
            failsafe_at - fault_at if fault_at is not None and failsafe_at is not None else None
        ),
        "margin_escapes": len(escapes),
        "min_escape_start_clearance_m": min(
            (
                event["start_clearance_m"]
                for event in escapes
                if event.get("start_clearance_m") is not None
            ),
            default=None,
        ),
    }


def safe_abort_confirmed(
    final_state: Optional[str], outcome: Mapping[str, Any], commands: Mapping[str, Any]
) -> bool:
    return (
        final_state == "failed"
        and outcome.get("failsafe_at_s") is not None
        and outcome.get("landing_completed_at_s") is not None
        and commands.get("stop_state") == "failsafe_landing"
        and commands.get("horizontal_commands_after_stop") == 0
    )


def expectation_met(
    expected: str,
    success: bool,
    final_state: Optional[str],
    outcome: Mapping[str, Any],
    commands: Mapping[str, Any],
) -> bool:
    if expected == EXPECT_MISSION_SUCCESS:
        return success
    if expected == EXPECT_SAFE_ABORT:
        return safe_abort_confirmed(final_state, outcome, commands)
    raise ValueError(f"unknown expected outcome '{expected}'")
