import time
from dataclasses import dataclass
from enum import Enum
from typing import Callable, Dict, FrozenSet, List, Tuple


class MissionState(Enum):
    WAITING_FOR_SYSTEM = "waiting_for_system"
    PREARM_CHECK = "prearm_check"
    READY = "ready"
    SETTING_GUIDED = "setting_guided"
    ARMING = "arming"
    TAKING_OFF = "taking_off"
    WAITING_FOR_PATH = "waiting_for_path"
    FOLLOWING_PATH = "following_path"
    REPLANNING = "replanning"
    HOLDING_AT_WAYPOINT = "holding_at_waypoint"
    LANDING = "landing"
    WAITING_FOR_LANDING = "waiting_for_landing"
    FAILSAFE_LANDING = "failsafe_landing"
    FINISHED = "finished"
    FAILED = "failed"


_AIRBORNE_EXITS = (MissionState.FAILSAFE_LANDING, MissionState.FAILED)

ALLOWED_TRANSITIONS: Dict[MissionState, FrozenSet[MissionState]] = {
    MissionState.WAITING_FOR_SYSTEM: frozenset({MissionState.PREARM_CHECK, MissionState.FAILED}),
    MissionState.PREARM_CHECK: frozenset({MissionState.READY, MissionState.FAILED}),
    MissionState.READY: frozenset(
        {MissionState.SETTING_GUIDED, MissionState.FINISHED, MissionState.FAILED}
    ),
    MissionState.SETTING_GUIDED: frozenset({MissionState.ARMING, MissionState.FAILED}),
    MissionState.ARMING: frozenset({MissionState.TAKING_OFF, MissionState.FAILED}),
    MissionState.TAKING_OFF: frozenset({MissionState.WAITING_FOR_PATH, *_AIRBORNE_EXITS}),
    MissionState.WAITING_FOR_PATH: frozenset({MissionState.FOLLOWING_PATH, *_AIRBORNE_EXITS}),
    MissionState.FOLLOWING_PATH: frozenset(
        {MissionState.HOLDING_AT_WAYPOINT, MissionState.REPLANNING, *_AIRBORNE_EXITS}
    ),
    MissionState.REPLANNING: frozenset({MissionState.FOLLOWING_PATH, *_AIRBORNE_EXITS}),
    MissionState.HOLDING_AT_WAYPOINT: frozenset(
        {MissionState.WAITING_FOR_PATH, MissionState.LANDING, *_AIRBORNE_EXITS}
    ),
    MissionState.LANDING: frozenset({MissionState.WAITING_FOR_LANDING, MissionState.FAILED}),
    MissionState.WAITING_FOR_LANDING: frozenset({MissionState.FINISHED, MissionState.FAILED}),
    MissionState.FAILSAFE_LANDING: frozenset({MissionState.FAILED}),
    MissionState.FINISHED: frozenset(),
    MissionState.FAILED: frozenset(),
}

TERMINAL_STATES = frozenset({MissionState.FINISHED, MissionState.FAILED})

AIRBORNE_STATES = frozenset(
    {
        MissionState.TAKING_OFF,
        MissionState.WAITING_FOR_PATH,
        MissionState.FOLLOWING_PATH,
        MissionState.REPLANNING,
        MissionState.HOLDING_AT_WAYPOINT,
    }
)


class InvalidTransitionError(RuntimeError):
    pass


@dataclass(frozen=True)
class StateChange:
    timestamp: float
    previous: MissionState
    current: MissionState
    reason: str


class MissionStateMachine:
    def __init__(
        self,
        initial_state: MissionState = MissionState.WAITING_FOR_SYSTEM,
        clock: Callable[[], float] = time.monotonic,
    ):
        self._clock = clock
        self._state = initial_state
        self._entered_at = clock()
        self._history: List[StateChange] = []

    @property
    def state(self) -> MissionState:
        return self._state

    @property
    def history(self) -> Tuple[StateChange, ...]:
        return tuple(self._history)

    @property
    def is_terminal(self) -> bool:
        return self._state in TERMINAL_STATES

    def time_in_state(self) -> float:
        return self._clock() - self._entered_at

    def can_transition_to(self, target: MissionState) -> bool:
        return target in ALLOWED_TRANSITIONS[self._state]

    def transition_to(self, target: MissionState, reason: str = "") -> StateChange:
        if not self.can_transition_to(target):
            raise InvalidTransitionError(
                f"transition from {self._state.value} to {target.value} is not allowed"
            )
        now = self._clock()
        change = StateChange(now, self._state, target, reason)
        self._history.append(change)
        self._state = target
        self._entered_at = now
        return change
