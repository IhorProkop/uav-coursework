import pytest

from uav_mission.core.limits import (
    ParameterError,
    validated_safety_margin,
    validated_speed_limit,
    validated_waypoint_tolerance,
)
from uav_mission.core.watchdog import Watchdog, WatchdogGroup


def test_watchdog_is_not_expired_before_timeout(clock):
    watchdog = Watchdog(2.0, clock)
    clock.advance(2.0)
    assert not watchdog.is_expired()
    assert not watchdog.has_been_fed


def test_watchdog_expires_when_never_fed(clock):
    watchdog = Watchdog(2.0, clock)
    clock.advance(2.1)
    assert watchdog.is_expired()


def test_feeding_postpones_expiration(clock):
    watchdog = Watchdog(2.0, clock)
    clock.advance(1.5)
    watchdog.feed()
    clock.advance(1.5)
    assert not watchdog.is_expired()
    assert watchdog.has_been_fed
    assert watchdog.age() == 1.5


def test_watchdog_expires_after_data_stops(clock):
    watchdog = Watchdog(0.5, clock)
    watchdog.feed()
    clock.advance(0.6)
    assert watchdog.is_expired()


def test_restart_gives_new_grace_period(clock):
    watchdog = Watchdog(1.0, clock)
    watchdog.feed()
    clock.advance(5.0)
    watchdog.restart()
    assert not watchdog.is_expired()
    assert not watchdog.has_been_fed
    assert watchdog.timeout == 1.0


@pytest.mark.parametrize("timeout", [0.0, -1.0])
def test_watchdog_requires_positive_timeout(clock, timeout):
    with pytest.raises(ValueError):
        Watchdog(timeout, clock)


def test_group_reports_only_expired_sources(clock):
    group = WatchdogGroup(clock)
    group.add("odometry", 1.0)
    group.add("scan", 1.0)
    group.add("map", 5.0)
    clock.advance(0.8)
    group.feed("odometry")
    clock.advance(0.8)
    assert group.expired() == ["scan"]


def test_group_restart_clears_expired_sources(clock):
    group = WatchdogGroup(clock)
    group.add("odometry", 1.0)
    clock.advance(3.0)
    assert group.expired() == ["odometry"]
    group.restart_all()
    assert group.expired() == []


def test_group_rejects_duplicate_names(clock):
    group = WatchdogGroup(clock)
    group.add("scan", 1.0)
    with pytest.raises(ValueError):
        group.add("scan", 2.0)


def test_group_rejects_unknown_source(clock):
    with pytest.raises(KeyError):
        WatchdogGroup(clock).feed("camera")


@pytest.mark.parametrize("margin", [0.3, 0.6, 0.9])
def test_allowed_safety_margin_is_accepted(margin):
    assert validated_safety_margin(margin) == margin


@pytest.mark.parametrize("margin", [0.29, 0.0, -0.5])
def test_safety_margin_below_minimum_is_rejected(margin):
    with pytest.raises(ParameterError):
        validated_safety_margin(margin)


@pytest.mark.parametrize("speed", [0.3, 0.6, 1.0])
def test_allowed_speed_limit_is_accepted(speed):
    assert validated_speed_limit(speed) == speed


@pytest.mark.parametrize("speed", [0.29, 1.01, 0.0, -0.6])
def test_speed_limit_outside_range_is_rejected(speed):
    with pytest.raises(ParameterError):
        validated_speed_limit(speed)


@pytest.mark.parametrize("tolerance", [0.1, 0.2, 0.4])
def test_positive_waypoint_tolerance_is_accepted(tolerance):
    assert validated_waypoint_tolerance(tolerance) == tolerance


@pytest.mark.parametrize("tolerance", [0.0, -0.2])
def test_non_positive_waypoint_tolerance_is_rejected(tolerance):
    with pytest.raises(ParameterError):
        validated_waypoint_tolerance(tolerance)
