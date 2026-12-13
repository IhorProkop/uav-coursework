from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, Mapping, Optional, Tuple


class SupervisionAction(Enum):
    CONTINUE = "continue"
    FAILSAFE = "failsafe"
    DISARMED = "disarmed"


@dataclass(frozen=True)
class SupervisionLimits:
    disarm_grace: float
    mission_timeout: float
    safety_status_timeout: float
    stop_before_replan: float


@dataclass(frozen=True)
class SupervisionResult:
    action: SupervisionAction
    reason: str = ""
    events: Tuple[Tuple[str, Dict[str, Any]], ...] = field(default_factory=tuple)
    request_replan: bool = False


CONTINUE = SupervisionResult(SupervisionAction.CONTINUE)


class FlightSupervisor:
    def __init__(self, limits: SupervisionLimits):
        self._limits = limits
        self._disarmed_since: Optional[float] = None
        self._stop_since: Optional[float] = None
        self._replan_requested = False

    @property
    def replan_requested(self) -> bool:
        return self._replan_requested

    def clear_replan_request(self) -> None:
        self._replan_requested = False

    def check(
        self,
        now: float,
        armed: Optional[bool],
        takeoff_started_at: Optional[float],
        safety: Optional[Mapping[str, Any]],
        safety_seen_at: Optional[float],
        following_path: bool,
    ) -> SupervisionResult:
        limits = self._limits
        if armed is False:
            if self._disarmed_since is None:
                self._disarmed_since = now
            elif now - self._disarmed_since > limits.disarm_grace:
                return SupervisionResult(
                    SupervisionAction.DISARMED, "vehicle disarmed unexpectedly in flight"
                )
        else:
            self._disarmed_since = None
        if takeoff_started_at is not None and now - takeoff_started_at > limits.mission_timeout:
            return SupervisionResult(SupervisionAction.FAILSAFE, "mission time limit exceeded")
        if safety_seen_at is None or now - safety_seen_at > limits.safety_status_timeout:
            return SupervisionResult(
                SupervisionAction.FAILSAFE, "safety monitor status is missing"
            )
        level = safety.get("level") if safety else None
        reasons = list(safety.get("reasons", [])) if safety else []
        if level == "critical":
            return SupervisionResult(SupervisionAction.FAILSAFE, "safety: " + "; ".join(reasons))
        if level != "stop" or not following_path:
            self._stop_since = None
            return CONTINUE
        events = []
        if self._stop_since is None:
            self._stop_since = now
            events.append(("safety_stop", {"reasons": reasons}))
        request = (
            not self._replan_requested and now - self._stop_since >= limits.stop_before_replan
        )
        if request:
            self._replan_requested = True
            events.append(("replan_requested", {"reason": "obstacle ahead"}))
        return SupervisionResult(SupervisionAction.CONTINUE, "", tuple(events), request)
