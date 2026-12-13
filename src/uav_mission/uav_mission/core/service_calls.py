from typing import Optional


class ServiceCallTracker:
    def __init__(self, max_attempts: int, retry_period: float, call_timeout: float):
        if max_attempts < 1:
            raise ValueError("service calls need at least one attempt")
        if retry_period < 0.0 or call_timeout <= 0.0:
            raise ValueError("service retry period and timeout must be positive")
        self._max_attempts = max_attempts
        self._retry_period = retry_period
        self._call_timeout = call_timeout
        self._pending: Optional[str] = None
        self._deadline = 0.0
        self._attempts = 0
        self._next_attempt_at = 0.0

    @property
    def attempts(self) -> int:
        return self._attempts

    @property
    def pending(self) -> Optional[str]:
        return self._pending

    def ready(self, now: float) -> bool:
        return self._pending is None and now >= self._next_attempt_at

    def start(self, label: str, now: float) -> None:
        self._pending = label
        self._deadline = now + self._call_timeout

    def finish(self) -> None:
        self._pending = None

    def expired(self, now: float) -> Optional[str]:
        if self._pending is None or now <= self._deadline:
            return None
        label = self._pending
        self._pending = None
        return label

    def record_failure(self, now: float) -> bool:
        self._attempts += 1
        if self._attempts >= self._max_attempts:
            return True
        self._next_attempt_at = now + self._retry_period
        return False

    def retry_later(self, now: float) -> None:
        self._next_attempt_at = now + self._retry_period

    def reset(self) -> None:
        self._pending = None
        self._attempts = 0
        self._next_attempt_at = 0.0
