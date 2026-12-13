from dataclasses import dataclass
from enum import Enum
from typing import Any, Dict, List, Mapping, Optional

from .mission_fsm import MissionState
from .mission_progress import HoldOutcome, HoldResult

BLOCKING_STATUSES = frozenset({"path_blocked", "off_path", "replanning"})


class StepKind(Enum):
    STAY = "stay"
    ADVANCE = "advance"
    FAIL = "fail"


@dataclass(frozen=True)
class Step:
    kind: StepKind
    state: Optional[MissionState] = None
    reason: str = ""


STAY = Step(StepKind.STAY)


def advance(state: MissionState, reason: str) -> Step:
    return Step(StepKind.ADVANCE, state, reason)


def fail(reason: str) -> Step:
    return Step(StepKind.FAIL, None, reason)


class PlanFeedback:
    def __init__(self):
        self.goal_stamp: Optional[List[int]] = None
        self.plan_ready = False
        self.gave_up = ""
        self.blocked = False

    def new_goal(self, stamp: List[int]) -> None:
        self.goal_stamp = list(stamp)
        self.plan_ready = False
        self.gave_up = ""
        self.blocked = False

    def _matches(self, payload: Optional[Mapping[str, Any]]) -> bool:
        return payload is not None and payload.get("goal_stamp") == self.goal_stamp

    def on_plan_info(self, payload: Optional[Mapping[str, Any]]) -> bool:
        if not self._matches(payload):
            return False
        self.plan_ready = True
        self.blocked = False
        return True

    def on_planner_status(self, payload: Optional[Mapping[str, Any]]) -> bool:
        if not self._matches(payload):
            return False
        status = payload.get("status")
        if status == "no_path":
            self.gave_up = str(payload.get("reason", "no path"))
        elif status in BLOCKING_STATUSES:
            self.blocked = True
        return True

    def await_new_plan(self) -> None:
        self.plan_ready = False


def waiting_for_path_step(
    feedback: PlanFeedback, waited: float, path_wait_timeout: float, leg: int
) -> Step:
    if feedback.gave_up:
        return fail(f"no path to waypoint {leg}: {feedback.gave_up}")
    if feedback.plan_ready:
        return advance(MissionState.FOLLOWING_PATH, f"path to waypoint {leg}")
    if waited > path_wait_timeout:
        return fail("planner did not publish a path in time")
    return STAY


def following_step(
    feedback: PlanFeedback,
    leg_elapsed: float,
    leg_timeout: float,
    distance_to_target: Optional[float],
    tolerance: float,
    leg: int,
) -> Step:
    if leg_elapsed > leg_timeout:
        return fail(f"waypoint {leg} not reached in time")
    if feedback.gave_up:
        return fail(f"planner gave up: {feedback.gave_up}")
    if feedback.blocked:
        return advance(MissionState.REPLANNING, "current path is blocked, waiting for a new one")
    if distance_to_target is not None and distance_to_target <= tolerance:
        return advance(
            MissionState.HOLDING_AT_WAYPOINT, f"waypoint {leg} within tolerance, holding"
        )
    return STAY


def replanning_step(feedback: PlanFeedback, waited: float, replan_timeout: float) -> Step:
    if feedback.gave_up:
        return fail(f"planner gave up: {feedback.gave_up}")
    if feedback.plan_ready:
        return advance(MissionState.FOLLOWING_PATH, "new path received")
    if waited > replan_timeout:
        return fail("no route update after blocking")
    return STAY


def hold_step(result: HoldResult, recorded_leg: int) -> Step:
    if result.outcome is HoldOutcome.ROUTE_COMPLETE:
        return advance(MissionState.LANDING, "last waypoint reached")
    if result.outcome is HoldOutcome.REAPPROACH:
        return advance(
            MissionState.WAITING_FOR_PATH, f"drifted to {result.error:.3f} m, approaching again"
        )
    return advance(
        MissionState.WAITING_FOR_PATH,
        f"waypoint {recorded_leg} recorded, error {result.error:.3f} m",
    )


def waypoint_result_payload(
    result: HoldResult, current_index: int, height: Optional[float]
) -> Dict[str, Any]:
    payload: Dict[str, Any] = {
        "leg": current_index - (0 if result.record is None else 1),
        "outcome": result.outcome.value,
        "error": result.error,
        "height": height,
    }
    if result.record is not None:
        payload.update(
            {
                "index": result.record.index,
                "target": result.record.target,
                "actual": result.record.actual,
                "within_tolerance": result.record.within_tolerance,
            }
        )
    return payload


def landing_outcome(all_within_tolerance: bool) -> Step:
    if all_within_tolerance:
        return advance(MissionState.FINISHED, "all waypoints reached, landed")
    return advance(MissionState.FINISHED, "route completed with waypoint errors, landed")


class TakeoffMonitor:
    def __init__(self, altitude: float, altitude_ratio: float, stabilize_duration: float):
        if altitude <= 0.0 or not 0.0 < altitude_ratio <= 1.0:
            raise ValueError("takeoff altitude and ratio must be positive")
        self._threshold = altitude * altitude_ratio
        self._stabilize_duration = stabilize_duration
        self._reached_at: Optional[float] = None

    def update(self, height: Optional[float], now: float) -> bool:
        if height is None:
            return False
        if height < self._threshold:
            self._reached_at = None
            return False
        if self._reached_at is None:
            self._reached_at = now
        return now - self._reached_at >= self._stabilize_duration


class LandingDetector:
    def __init__(self, settle_duration: float):
        if settle_duration < 0.0:
            raise ValueError("landing settle duration must not be negative")
        self._settle_duration = settle_duration
        self._on_ground_since: Optional[float] = None

    def update(self, flying: Optional[bool], now: float) -> bool:
        if flying is None or flying:
            self._on_ground_since = None
            return False
        if self._on_ground_since is None:
            self._on_ground_since = now
        return now - self._on_ground_since >= self._settle_duration


def mission_state_payload(
    state: MissionState,
    reason: str,
    scenario: str,
    leg: Optional[int],
    legs: int,
    target,
    start,
    tolerance: float,
) -> Dict[str, Any]:
    return {
        "state": state.value,
        "reason": reason,
        "scenario": scenario,
        "leg": leg,
        "legs": legs,
        "target": target,
        "start": start,
        "tolerance": tolerance,
    }
