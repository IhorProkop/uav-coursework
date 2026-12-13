import pytest

from uav_mission.core.run_summary import (
    CommandLog,
    expectation_met,
    flight_performed,
    mission_success,
    obstacle_boxes,
    plan_record_from_payload,
    safe_abort_confirmed,
    safety_outcome,
    safety_stop_count,
    waypoint_record_from_payload,
)

PLAN = {
    "leg": None,
    "is_replan": 1,
    "planned_length_m": "2.5",
    "planning_time_ms": 10,
    "expanded_cells": 40.0,
    "orthogonal_moves": 30,
    "diagonal_moves": 0,
    "turns": 2,
}


def test_plan_record_is_built_from_json_payload():
    record = plan_record_from_payload(PLAN)
    assert record.leg_index == 0
    assert record.is_replan
    assert record.planned_length_m == 2.5
    assert record.expanded_cells == 40


def test_waypoint_record_only_for_recorded_results():
    assert waypoint_record_from_payload({"leg": 0, "outcome": "reapproach"}) is None
    record = waypoint_record_from_payload(
        {"index": 1, "target": [1, 2], "actual": [1.1, 2], "error": 0.1, "within_tolerance": 1}
    )
    assert record.target == (1, 2)
    assert record.within_tolerance is True


def results(*within):
    return [{"index": index, "within_tolerance": flag} for index, flag in enumerate(within)]


def test_mission_success_rules():
    assert mission_success("finished", [], 5, False)
    assert not mission_success("failed", [], 5, False)
    assert mission_success("finished", results(True, True) + [{"leg": 1}], 2, True)
    assert not mission_success("finished", results(True, False), 2, True)
    assert not mission_success("finished", results(True), 2, True)
    assert not mission_success("failed", results(True, True), 2, True)


def test_event_counters_and_obstacle_boxes():
    events = [
        {"event": "takeoff_accepted"},
        {"event": "safety_level_changed", "level": "stop"},
        {"event": "safety_level_changed", "level": "ok"},
        {"event": "safety_level_changed", "level": "stop"},
    ]
    assert flight_performed(events)
    assert not flight_performed(events[1:])
    assert safety_stop_count(events) == 2
    boxes = obstacle_boxes(
        [{"center_map": [1, 2], "size": [0.4, 0.5, 2]}, {"center_map": None, "size": [1, 1, 1]}]
    )
    assert boxes == [((1, 2), (0.4, 0.5))]


def test_command_log_counts_commands_after_the_stop_state():
    log = CommandLog()
    log.on_command((0.3, 0.0, 0.1), 1.0)
    log.on_state("following_path", 1.5)
    log.on_state("failsafe_landing", 2.0)
    log.on_state("failed", 9.0)
    log.on_command((0.0, 0.0, 0.0), 2.1)
    summary = log.summary()
    assert summary == {
        "stop_state": "failsafe_landing",
        "stop_state_entered_s": 2.0,
        "commands_total": 2,
        "commands_after_stop": 1,
        "horizontal_commands_after_stop": 0,
        "last_command_s": 2.1,
        "last_horizontal_command_s": 1.0,
    }
    log.on_command((0.0, 0.2, 0.0), 3.0)
    assert log.summary()["horizontal_commands_after_stop"] == 1


ABORT_EVENTS = [
    {"event": "safety_level_changed", "level": "critical", "reasons": ["boot"], "time_s": 0.1},
    {"event": "takeoff_accepted", "time_s": 13.0},
    {"event": "state_changed", "state": "following_path", "time_s": 20.0},
    {"event": "obstacle_spawned", "time_s": 22.0},
    {"source": "planner", "event": "path_blocked", "time_s": 22.4},
    {"source": "planner", "event": "safety_margin_escape", "start_clearance_m": 0.4,
     "time_s": 22.5},
    {"source": "planner", "event": "safety_margin_escape", "start_clearance_m": None,
     "time_s": 23.0},
    {"source": "planner", "event": "no_path", "reason": "no route", "time_s": 34.0},
    {"event": "safety_level_changed", "level": "critical", "reasons": ["x"], "time_s": 34.5},
    {"event": "state_changed", "state": "failsafe_landing", "reason": "gave up", "time_s": 34.1},
    {"event": "landing_completed", "time_s": 40.0},
    {"event": "state_changed", "state": "failed", "time_s": 40.1},
]


def test_safety_outcome_extracts_fault_chain():
    outcome = safety_outcome(ABORT_EVENTS)
    assert outcome["fault_event"] == "obstacle_spawned"
    assert outcome["path_blocked_at_s"] == 22.4
    assert outcome["no_path_reason"] == "no route"
    assert outcome["critical_reasons"] == ["x"]
    assert outcome["failsafe_reason"] == "gave up"
    assert outcome["fault_to_failsafe_s"] == pytest.approx(12.1)
    assert outcome["landing_completed_at_s"] == 40.0
    assert outcome["failed_at_s"] == 40.1
    assert outcome["margin_escapes"] == 2
    assert outcome["min_escape_start_clearance_m"] == 0.4


def test_safety_outcome_without_fault_starts_at_takeoff():
    outcome = safety_outcome(ABORT_EVENTS[:2] + [ABORT_EVENTS[0] | {"time_s": 30.0}])
    assert outcome["critical_at_s"] == 30.0
    assert safety_outcome(ABORT_EVENTS[:1])["critical_at_s"] == 0.1


def test_safety_outcome_of_nominal_run_is_empty():
    outcome = safety_outcome([{"event": "landing_completed", "time_s": 50.0}])
    assert outcome["fault_event"] is None
    assert outcome["fault_to_failsafe_s"] is None
    assert outcome["margin_escapes"] == 0
    assert outcome["min_escape_start_clearance_m"] is None


def test_safe_abort_requires_landing_and_silent_commands():
    outcome = safety_outcome(ABORT_EVENTS)
    commands = {"stop_state": "failsafe_landing", "horizontal_commands_after_stop": 0}
    assert safe_abort_confirmed("failed", outcome, commands)
    assert not safe_abort_confirmed("finished", outcome, commands)
    assert not safe_abort_confirmed(
        "failed", outcome, dict(commands, horizontal_commands_after_stop=3)
    )
    assert not safe_abort_confirmed("failed", dict(outcome, landing_completed_at_s=None), commands)


def test_expectation_met_by_expected_outcome():
    outcome = safety_outcome(ABORT_EVENTS)
    commands = {"stop_state": "failsafe_landing", "horizontal_commands_after_stop": 0}
    assert expectation_met("mission_success", True, "finished", {}, {})
    assert not expectation_met("mission_success", False, "failed", outcome, commands)
    assert expectation_met("safe_abort", False, "failed", outcome, commands)
    with pytest.raises(ValueError):
        expectation_met("anything", True, "finished", {}, {})
