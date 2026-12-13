import math

import pytest

from uav_mission.core.path_tracking import PathTracker
from uav_mission.core.replan_policy import (
    PathProblem,
    ReplanSchedule,
    ValidationSettings,
    detect_path_problem,
)
from uav_mission.core.safety_assessment import (
    SafetyLevel,
    SafetyThresholds,
    ScanSample,
    assess_safety,
    motion_direction_in_body,
)

THRESHOLDS = SafetyThresholds(
    stop_distance=0.5, critical_distance=0.3, sector_half_width=math.radians(30), moving_speed=0.05
)


def ring_scan(default=3.0, overrides=None):
    count = 360
    ranges = [default] * count
    for degrees, value in (overrides or {}).items():
        ranges[(degrees + 180) % count] = value
    return ScanSample(ranges, -math.pi, 2 * math.pi / count, 0.1, 10.0)


def test_clear_scan_is_ok():
    result = assess_safety(ring_scan(), (0.5, 0.0), 0.0, [], THRESHOLDS)
    assert result.level is SafetyLevel.OK
    assert result.reasons == ()
    assert result.min_range == pytest.approx(3.0)
    assert result.min_range_ahead == pytest.approx(3.0)


def test_obstacle_ahead_of_motion_requests_stop():
    scan = ring_scan(overrides={0: 0.45})
    result = assess_safety(scan, (0.5, 0.0), 0.0, [], THRESHOLDS)
    assert result.level is SafetyLevel.STOP
    assert "ahead" in result.reasons[0]


def test_obstacle_behind_motion_is_ignored():
    scan = ring_scan(overrides={180: 0.45})
    result = assess_safety(scan, (0.5, 0.0), 0.0, [], THRESHOLDS)
    assert result.level is SafetyLevel.OK


def test_hovering_does_not_check_the_motion_sector():
    scan = ring_scan(overrides={0: 0.45})
    result = assess_safety(scan, (0.0, 0.0), 0.0, [], THRESHOLDS)
    assert result.level is SafetyLevel.OK
    assert result.min_range_ahead is None


def test_motion_sector_uses_body_yaw():
    scan = ring_scan(overrides={-90: 0.45})
    result = assess_safety(scan, (0.5, 0.0), math.pi / 2, [], THRESHOLDS)
    assert result.level is SafetyLevel.STOP
    assert motion_direction_in_body((0.0, 1.0), 0.0) == pytest.approx(math.pi / 2)


def test_obstacle_closer_than_critical_distance_is_critical():
    scan = ring_scan(overrides={90: 0.25})
    result = assess_safety(scan, (0.0, 0.0), 0.0, [], THRESHOLDS)
    assert result.level is SafetyLevel.CRITICAL
    assert result.min_range == pytest.approx(0.25)


def test_stale_data_is_critical():
    result = assess_safety(ring_scan(), (0.0, 0.0), 0.0, ["odometry"], THRESHOLDS)
    assert result.level is SafetyLevel.CRITICAL
    assert result.reasons == ("no fresh data: odometry",)


def test_missing_scan_is_critical():
    result = assess_safety(None, (0.0, 0.0), 0.0, [], THRESHOLDS)
    assert result.level is SafetyLevel.CRITICAL
    assert result.reasons == ("no lidar data",)


@pytest.mark.parametrize(
    "stop, critical, half_width",
    [(0.5, 0.0, 0.5), (0.2, 0.3, 0.5), (0.5, 0.3, 0.0), (0.5, 0.3, 4.0)],
)
def test_thresholds_are_validated(stop, critical, half_width):
    with pytest.raises(ValueError):
        SafetyThresholds(stop, critical, half_width, 0.05)


VALIDATION = ValidationSettings(skip_distance=0.3, off_path_distance=0.8)


def test_clear_path_has_no_problem(make_grid):
    grid = make_grid(["......", "......", "......"])
    tracker = PathTracker([(0.5, 0.5), (5.5, 0.5)], 0.4)
    tracker.update((0.5, 0.5))
    assert detect_path_problem(tracker, grid, VALIDATION) is None


def test_obstacle_on_remaining_path_is_detected(make_grid):
    grid = make_grid(["...#..", "......", "......"])
    tracker = PathTracker([(0.5, 0.5), (5.5, 0.5)], 0.4)
    tracker.update((0.5, 0.5))
    assert detect_path_problem(tracker, grid, VALIDATION) is PathProblem.BLOCKED


def test_obstacle_already_passed_is_ignored(make_grid):
    grid = make_grid([".#....", "......", "......"])
    tracker = PathTracker([(0.5, 0.5), (5.5, 0.5)], 0.4)
    tracker.update((3.0, 0.5))
    assert detect_path_problem(tracker, grid, VALIDATION) is None


def test_blocked_cell_under_the_drone_is_skipped(make_grid):
    grid = make_grid(["#.....", "......", "......"])
    tracker = PathTracker([(0.5, 0.5), (5.5, 0.5)], 0.4)
    tracker.update((0.5, 0.5))
    settings = ValidationSettings(skip_distance=0.6, off_path_distance=0.8)
    assert detect_path_problem(tracker, grid, settings) is None


def test_leaving_the_path_is_detected(make_grid):
    grid = make_grid(["......", "......", "......"])
    tracker = PathTracker([(0.5, 0.5), (5.5, 0.5)], 0.4)
    tracker.update((2.0, 2.0))
    assert detect_path_problem(tracker, grid, VALIDATION) is PathProblem.OFF_PATH


def test_finished_path_has_no_problem(make_grid):
    grid = make_grid(["......"])
    tracker = PathTracker([(0.5, 0.5), (1.0, 0.5)], 0.4)
    tracker.update((1.0, 0.5))
    assert detect_path_problem(tracker, grid, VALIDATION) is None


def test_schedule_waits_for_braking_before_planning():
    schedule = ReplanSchedule(brake_duration=1.0, timeout=5.0, retry_period=0.5)
    assert not schedule.pending
    assert schedule.request(10.0, brake=True)
    assert not schedule.request(10.5, brake=True)
    assert not schedule.is_due(10.5)
    assert schedule.is_due(11.0)
    assert schedule.elapsed(11.0) == pytest.approx(1.0)


def test_schedule_without_braking_is_due_immediately():
    schedule = ReplanSchedule(1.0, 5.0, 0.5)
    schedule.request(3.0, brake=False)
    assert schedule.is_due(3.0)


def test_schedule_retries_until_timeout():
    schedule = ReplanSchedule(0.0, 2.0, 0.5)
    schedule.request(0.0, brake=False)
    assert not schedule.record_failure(1.0)
    assert not schedule.is_due(1.2)
    assert schedule.is_due(1.5)
    assert schedule.record_failure(2.0)


def test_schedule_success_and_cancel_clear_the_request():
    schedule = ReplanSchedule(0.0, 2.0, 0.5)
    schedule.request(0.0, brake=False)
    schedule.record_success()
    assert not schedule.pending
    assert not schedule.is_due(100.0)
    assert schedule.elapsed(100.0) == 0.0
    assert not schedule.record_failure(100.0)
    schedule.request(1.0, brake=False)
    schedule.cancel()
    assert not schedule.pending


@pytest.mark.parametrize(
    "brake, timeout, retry", [(-1.0, 1.0, 1.0), (0.0, 0.0, 1.0), (0.0, 1.0, 0.0)]
)
def test_schedule_rejects_bad_durations(brake, timeout, retry):
    with pytest.raises(ValueError):
        ReplanSchedule(brake, timeout, retry)
