import pytest

from uav_mission.core.service_calls import ServiceCallTracker


def test_call_is_ready_until_started_and_after_finish():
    tracker = ServiceCallTracker(3, 2.0, 10.0)
    assert tracker.ready(0.0)
    tracker.start("arm", 0.0)
    assert tracker.pending == "arm"
    assert not tracker.ready(1.0)
    tracker.finish()
    assert tracker.pending is None
    assert tracker.ready(1.0)


def test_pending_call_expires_after_timeout_once():
    tracker = ServiceCallTracker(3, 2.0, 10.0)
    tracker.start("takeoff", 5.0)
    assert tracker.expired(15.0) is None
    assert tracker.expired(15.1) == "takeoff"
    assert tracker.pending is None
    assert tracker.expired(30.0) is None


def test_failures_are_retried_after_period_until_attempts_run_out():
    tracker = ServiceCallTracker(3, 2.0, 10.0)
    assert not tracker.record_failure(0.0)
    assert not tracker.ready(1.9)
    assert tracker.ready(2.0)
    assert not tracker.record_failure(2.0)
    assert tracker.record_failure(4.0)
    assert tracker.attempts == 3


def test_retry_later_and_reset():
    tracker = ServiceCallTracker(2, 1.5, 10.0)
    tracker.retry_later(3.0)
    assert not tracker.ready(4.0)
    assert tracker.attempts == 0
    tracker.record_failure(4.0)
    tracker.start("mode", 4.0)
    tracker.reset()
    assert tracker.ready(4.0)
    assert tracker.attempts == 0
    assert tracker.pending is None


@pytest.mark.parametrize("attempts, period, timeout", [(0, 1.0, 1.0), (1, -1.0, 1.0), (1, 1.0, 0)])
def test_invalid_settings_are_rejected(attempts, period, timeout):
    with pytest.raises(ValueError):
        ServiceCallTracker(attempts, period, timeout)
