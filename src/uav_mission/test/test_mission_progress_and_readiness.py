import pytest

from uav_mission.core.mission_progress import HoldOutcome, MissionProgress
from uav_mission.core.readiness import readiness_report

TARGETS = [(1.0, 0.0), (2.0, 0.0)]


def test_hold_must_last_the_configured_time():
    progress = MissionProgress(TARGETS, 0.2, 2.0, 1)
    assert not progress.is_holding
    assert not progress.hold_elapsed(0.0)
    progress.begin_hold(10.0)
    assert progress.is_holding
    assert not progress.hold_elapsed(11.9)
    assert progress.hold_elapsed(12.0)


def test_waypoints_are_confirmed_in_order_until_complete():
    progress = MissionProgress(TARGETS, 0.2, 0.0, 1)
    assert progress.current_target == (1.0, 0.0)
    assert progress.distance_to_target((1.0, 0.1)) == pytest.approx(0.1)
    first = progress.conclude_hold((1.0, 0.1))
    assert first.outcome is HoldOutcome.NEXT_WAYPOINT
    assert first.record.within_tolerance
    assert first.error == pytest.approx(0.1)
    assert progress.current_index == 1
    second = progress.conclude_hold((2.05, 0.0))
    assert second.outcome is HoldOutcome.ROUTE_COMPLETE
    assert progress.is_complete
    assert progress.current_target is None
    assert progress.all_within_tolerance()
    assert len(progress.records) == 2
    assert progress.targets == tuple(TARGETS)
    assert progress.tolerance == 0.2


def test_drift_outside_tolerance_triggers_reapproach_once():
    progress = MissionProgress(TARGETS, 0.2, 0.0, 1)
    progress.begin_hold(0.0)
    retry = progress.conclude_hold((1.5, 0.0))
    assert retry.outcome is HoldOutcome.REAPPROACH
    assert retry.record is None
    assert not progress.is_holding
    assert progress.current_index == 0
    accepted = progress.conclude_hold((1.5, 0.0))
    assert accepted.outcome is HoldOutcome.NEXT_WAYPOINT
    assert not accepted.record.within_tolerance
    second = progress.conclude_hold((2.6, 0.0))
    assert second.outcome is HoldOutcome.REAPPROACH


def test_route_with_missed_tolerance_is_not_fully_successful():
    progress = MissionProgress(TARGETS, 0.2, 0.0, 0)
    progress.conclude_hold((1.5, 0.0))
    assert not progress.all_within_tolerance()
    progress.conclude_hold((2.0, 0.0))
    assert progress.is_complete
    assert not progress.all_within_tolerance()


@pytest.mark.parametrize("hold, attempts", [(-1.0, 0), (0.0, -1)])
def test_progress_rejects_bad_settings(hold, attempts):
    with pytest.raises(ValueError):
        MissionProgress(TARGETS, 0.2, hold, attempts)


def test_readiness_lists_missing_checks():
    report = readiness_report([("odometry", True), ("map", False), ("tf map->base_link", False)])
    assert not report.is_ready
    assert report.missing == ("map", "tf map->base_link")
    assert report.as_dict() == {"odometry": True, "map": False, "tf map->base_link": False}


def test_readiness_passes_when_all_checks_pass():
    report = readiness_report([("odometry", 1), ("scan", True)])
    assert report.is_ready
    assert report.missing == ()


def test_readiness_needs_checks():
    with pytest.raises(ValueError):
        readiness_report([])
