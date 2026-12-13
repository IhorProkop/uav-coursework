from uav_mission.core.flight_supervision import (
    FlightSupervisor,
    SupervisionAction,
    SupervisionLimits,
)

LIMITS = SupervisionLimits(
    disarm_grace=2.0, mission_timeout=900.0, safety_status_timeout=2.0, stop_before_replan=1.0
)
OK = {"level": "ok", "reasons": []}


def check(supervisor, now, armed=True, takeoff=0.0, safety=OK, seen=None, following=True):
    return supervisor.check(now, armed, takeoff, safety, now if seen is None else seen, following)


def test_normal_flight_continues():
    result = check(FlightSupervisor(LIMITS), 10.0)
    assert result.action is SupervisionAction.CONTINUE
    assert result.events == ()
    assert not result.request_replan


def test_disarm_is_tolerated_during_grace_period_then_aborts():
    supervisor = FlightSupervisor(LIMITS)
    assert check(supervisor, 10.0, armed=False).action is SupervisionAction.CONTINUE
    assert check(supervisor, 12.0, armed=False).action is SupervisionAction.CONTINUE
    assert check(supervisor, 12.5, armed=True).action is SupervisionAction.CONTINUE
    assert check(supervisor, 13.0, armed=False).action is SupervisionAction.CONTINUE
    result = check(supervisor, 15.1, armed=False)
    assert result.action is SupervisionAction.DISARMED
    assert "disarmed" in result.reason


def test_unknown_arming_state_is_not_treated_as_disarm():
    supervisor = FlightSupervisor(LIMITS)
    check(supervisor, 0.0, armed=None)
    assert check(supervisor, 10.0, armed=None).action is SupervisionAction.CONTINUE


def test_mission_time_limit_triggers_failsafe():
    result = check(FlightSupervisor(LIMITS), 901.0, takeoff=0.0)
    assert result.action is SupervisionAction.FAILSAFE
    assert result.reason == "mission time limit exceeded"
    assert check(FlightSupervisor(LIMITS), 901.0, takeoff=None).action is (
        SupervisionAction.CONTINUE
    )


def test_missing_or_stale_safety_status_triggers_failsafe():
    supervisor = FlightSupervisor(LIMITS)
    missing = supervisor.check(5.0, True, 0.0, None, None, True)
    assert missing.action is SupervisionAction.FAILSAFE
    assert check(supervisor, 10.0, seen=7.9).action is SupervisionAction.FAILSAFE


def test_critical_safety_level_triggers_failsafe_with_reasons():
    safety = {"level": "critical", "reasons": ["no fresh data: scan", "x"]}
    result = check(FlightSupervisor(LIMITS), 3.0, safety=safety)
    assert result.action is SupervisionAction.FAILSAFE
    assert result.reason == "safety: no fresh data: scan; x"


def test_stop_level_requests_one_replan_after_delay():
    supervisor = FlightSupervisor(LIMITS)
    stop = {"level": "stop", "reasons": ["obstacle ahead at 0.40 m"]}
    first = check(supervisor, 1.0, safety=stop)
    assert first.events == (("safety_stop", {"reasons": ["obstacle ahead at 0.40 m"]}),)
    assert not first.request_replan
    assert check(supervisor, 1.5, safety=stop).events == ()
    second = check(supervisor, 2.0, safety=stop)
    assert second.request_replan
    assert second.events == (("replan_requested", {"reason": "obstacle ahead"}),)
    assert supervisor.replan_requested
    assert not check(supervisor, 3.0, safety=stop).request_replan
    supervisor.clear_replan_request()
    assert not supervisor.replan_requested


def test_stop_level_is_ignored_outside_path_following():
    supervisor = FlightSupervisor(LIMITS)
    stop = {"level": "stop", "reasons": []}
    result = check(supervisor, 1.0, safety=stop, following=False)
    assert result.events == ()
    check(supervisor, 2.0, safety=stop)
    assert check(supervisor, 2.5, safety=OK).events == ()
    assert check(supervisor, 3.0, safety=stop).events[0][0] == "safety_stop"
