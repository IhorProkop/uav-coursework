import pytest

from uav_mission.core.metrics import MissionMetrics, PlanRecord
from uav_mission.core.waypoint_tracker import WaypointRecord


def plan(leg, is_replan=False, length=5.0, time_ms=10.0, expanded=100, turns=2):
    return PlanRecord(leg, is_replan, length, time_ms, expanded, 40, 0, turns)


def test_empty_metrics_have_no_measured_values():
    summary = MissionMetrics().summary()
    assert summary["planned_path_length_m"] == 0
    assert summary["travelled_distance_m"] == 0.0
    assert summary["planning_time_mean_ms"] is None
    assert summary["planning_time_max_ms"] is None
    assert summary["mission_duration_s"] is None
    assert summary["min_obstacle_distance_m"] is None
    assert summary["waypoint_error_mean_m"] is None
    assert summary["waypoint_error_max_m"] is None
    assert summary["replans"] == 0
    assert summary["success"] is False


def test_studied_parameter_is_reported():
    summary = MissionMetrics("waypoint_tolerance", "0.2").summary()
    assert summary["studied_parameter"] == "waypoint_tolerance"
    assert summary["parameter_value"] == "0.2"


def test_planned_length_counts_only_initial_plans():
    metrics = MissionMetrics()
    metrics.record_plan(plan(0, length=4.0))
    metrics.record_plan(plan(1, length=3.0))
    metrics.record_plan(plan(1, is_replan=True, length=6.5))
    summary = metrics.summary()
    assert summary["planned_path_length_m"] == pytest.approx(7.0)
    assert summary["replans"] == 1
    assert metrics.replans == 1
    assert len(summary["plans"]) == 3
    assert summary["plans"][2]["is_replan"] is True


def test_planning_statistics_cover_all_plans():
    metrics = MissionMetrics()
    metrics.record_plan(plan(0, time_ms=10.0, expanded=100, turns=1))
    metrics.record_plan(plan(0, is_replan=True, time_ms=30.0, expanded=250, turns=4))
    summary = metrics.summary()
    assert summary["planning_time_mean_ms"] == pytest.approx(20.0)
    assert summary["planning_time_max_ms"] == 30.0
    assert summary["expanded_cells"] == 350
    assert summary["orthogonal_moves"] == 40
    assert summary["diagonal_moves"] == 0
    assert summary["turns"] == 1


def test_travelled_distance_sums_position_steps():
    metrics = MissionMetrics()
    for position in [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]:
        metrics.record_position(position)
    assert metrics.travelled_distance == pytest.approx(7.0)


def test_position_noise_below_deadband_is_not_accumulated():
    metrics = MissionMetrics(distance_deadband=0.01)
    metrics.record_position((0.0, 0.0))
    for _ in range(100):
        metrics.record_position((0.004, 0.0))
        metrics.record_position((0.0, 0.0))
    assert metrics.travelled_distance == 0.0


def test_slow_drift_is_accumulated_after_passing_deadband():
    metrics = MissionMetrics(distance_deadband=0.01)
    for step in range(11):
        metrics.record_position((0.004 * step, 0.0))
    assert metrics.travelled_distance == pytest.approx(0.036)


def test_minimum_obstacle_distance_is_tracked():
    metrics = MissionMetrics()
    for value in [2.5, 0.9, 1.4]:
        metrics.record_obstacle_distance(value)
    assert metrics.min_obstacle_distance == 0.9
    assert metrics.summary()["min_obstacle_distance_m"] == 0.9


def test_mission_duration_is_from_takeoff_to_landing():
    metrics = MissionMetrics()
    metrics.mark_takeoff_started(12.0)
    assert metrics.mission_duration() is None
    metrics.mark_landing_completed(95.5)
    assert metrics.mission_duration() == pytest.approx(83.5)


def test_waypoint_errors_are_summarised():
    metrics = MissionMetrics()
    metrics.record_waypoint(WaypointRecord(0, (1.0, 0.0), (0.9, 0.0), 0.1, True))
    metrics.record_waypoint(WaypointRecord(1, (2.0, 0.0), (1.7, 0.0), 0.3, False))
    summary = metrics.summary()
    assert summary["waypoint_errors_m"] == [0.1, 0.3]
    assert summary["waypoint_error_mean_m"] == pytest.approx(0.2)
    assert summary["waypoint_error_max_m"] == 0.3
    assert summary["waypoints_reached"] == 2


def test_result_and_reason_are_reported():
    metrics = MissionMetrics()
    metrics.finish(True, "all waypoints reached")
    summary = metrics.summary()
    assert summary["success"] is True
    assert summary["finish_reason"] == "all waypoints reached"
