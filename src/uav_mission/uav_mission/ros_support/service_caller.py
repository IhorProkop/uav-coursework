import time
from typing import Any, Callable, Optional

from ..core.service_calls import ServiceCallTracker


class ServiceCaller:
    def __init__(self, tracker: ServiceCallTracker):
        self.tracker = tracker
        self._future = None
        self._generation = 0

    def ready(self) -> bool:
        return self.tracker.ready(time.monotonic())

    def invalidate(self) -> None:
        self._generation += 1
        self._future = None
        self.tracker.reset()

    def call(
        self,
        client,
        request,
        label: str,
        on_response: Callable[[Any], None],
        on_error: Callable[[str], None],
    ) -> None:
        generation = self._generation
        future = client.call_async(request)
        self._future = future
        self.tracker.start(label, time.monotonic())

        def done(completed) -> None:
            if generation != self._generation or self.tracker.pending is None:
                return
            self.tracker.finish()
            self._future = None
            try:
                response = completed.result()
            except Exception as error:
                on_error(str(error))
                return
            on_response(response)

        future.add_done_callback(done)

    def expired(self, now: float) -> Optional[str]:
        label = self.tracker.expired(now)
        if label is not None and self._future is not None:
            self._future.cancel()
            self._future = None
        return label
