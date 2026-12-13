from typing import Optional

from .geometry import Point, distance

TRIGGER_AT_START = "at_start"
TRIGGER_ON_LEG = "on_leg"
TRIGGER_ON_HOLD = "on_hold"
TRIGGERS = (TRIGGER_AT_START, TRIGGER_ON_LEG, TRIGGER_ON_HOLD)
FOLLOWING_STATE = "following_path"
HOLDING_STATE = "holding_at_waypoint"


class MissionTrigger:
    def __init__(self, mode: str, leg: int, leg_distance: float):
        if mode not in TRIGGERS:
            raise ValueError(f"unknown trigger '{mode}', expected one of {', '.join(TRIGGERS)}")
        if leg_distance < 0.0:
            raise ValueError("trigger distance must not be negative")
        self._mode = mode
        self._leg = leg
        self._leg_distance = leg_distance
        self._leg_start: Optional[Point] = None

    @property
    def mode(self) -> str:
        return self._mode

    def update(self, state: str, leg: Optional[int], position: Optional[Point]) -> bool:
        if self._mode == TRIGGER_AT_START:
            return True
        if leg != self._leg:
            return False
        if self._mode == TRIGGER_ON_HOLD:
            return state == HOLDING_STATE
        if state != FOLLOWING_STATE or position is None:
            return False
        if self._leg_start is None:
            self._leg_start = position
        return distance(self._leg_start, position) >= self._leg_distance
