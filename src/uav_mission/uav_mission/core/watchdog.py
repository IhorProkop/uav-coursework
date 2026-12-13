import time
from typing import Callable, Dict, List, Optional


class Watchdog:
    def __init__(self, timeout: float, clock: Callable[[], float] = time.monotonic):
        if timeout <= 0.0:
            raise ValueError("watchdog timeout must be positive")
        self._timeout = timeout
        self._clock = clock
        self._started_at = clock()
        self._last_fed_at: Optional[float] = None

    @property
    def timeout(self) -> float:
        return self._timeout

    @property
    def has_been_fed(self) -> bool:
        return self._last_fed_at is not None

    def feed(self) -> None:
        self._last_fed_at = self._clock()

    def restart(self) -> None:
        self._started_at = self._clock()
        self._last_fed_at = None

    def age(self) -> float:
        reference = self._last_fed_at if self._last_fed_at is not None else self._started_at
        return self._clock() - reference

    def is_expired(self) -> bool:
        return self.age() > self._timeout


class WatchdogGroup:
    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self._clock = clock
        self._watchdogs: Dict[str, Watchdog] = {}

    def add(self, name: str, timeout: float) -> Watchdog:
        if name in self._watchdogs:
            raise ValueError(f"watchdog '{name}' is already registered")
        watchdog = Watchdog(timeout, self._clock)
        self._watchdogs[name] = watchdog
        return watchdog

    def feed(self, name: str) -> None:
        self._watchdogs[name].feed()

    def restart_all(self) -> None:
        for watchdog in self._watchdogs.values():
            watchdog.restart()

    def expired(self) -> List[str]:
        return [name for name, watchdog in self._watchdogs.items() if watchdog.is_expired()]
