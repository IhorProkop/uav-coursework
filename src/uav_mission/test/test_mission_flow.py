import pytest

from uav_mission.core.mission_flow import (
    STAY,
    LandingDetector,
    PlanFeedback,
    StepKind,
    TakeoffMonitor,
    following_step,
    hold_step,
    landing_outcome,
    mission_state_payload,
    replanning_step,
    waiting_for_path_step,
    waypoint_result_payload,
)
from uav_mission.core.mission_fsm import MissionState
from uav_mission.core.mission_progress import HoldOutcome, HoldResult, MissionProgress

STAMP = [12, 500]


def feedback_for_goal():
    feedback = PlanFeedback()
    feedback.new_goal(STAMP)
    return feedback


def test_plan_info_for_other_goal_is_ignored():
    feedback = feedback_for_goal()
    assert not feedback.on_plan_info({"goal_stamp": [1, 0]})
    assert not feedback.on_plan_info(None)
    assert not feedback.plan_ready
    assert feedback.on_plan_info({"goal_stamp": STAMP})
    assert feedback.plan_ready


@pytest.mark.parametrize("status", ["path_blocked", "off_path", "replanning"])
def test_blocking_statuses_mark_path_blocked_until_new_plan(status):
    feedback = feedback_for_goal()
    assert feedback.on_planner_status({"goal_stamp": STAMP, "status": status})
    assert feedback.blocked
    feedback.on_plan_info({"goal_stamp": STAMP})
    assert not feedback.blocked


def test_no_path_status_records_reason_and_new_goal_clears_it():
    feedback = feedback_for_goal()
    feedback.on_planner_status({"goal_stamp": STAMP, "status": "no_path", "reason": "walls"})
    assert feedback.gave_up == "walls"
    feedback.on_planner_status({"goal_stamp": STAMP, "status": "planning_failed"})
    assert feedback.gave_up == "walls"
    assert not feedback.on_planner_status({"goal_stamp": [0, 0], "status": "no_path"})
    feedback.new_goal([13, 0])
    assert feedback.gave_up == ""
    assert feedback.goal_stamp == [13, 0]


def test_waiting_for_path_decisions():
    feedback = feedback_for_goal()
    assert waiting_for_path_step(feedback, 1.0, 20.0, 2) == STAY
    timed_out = waiting_for_path_step(feedback, 20.5, 20.0, 2)
    assert timed_out.kind is StepKind.FAIL
    feedback.on_plan_info({"goal_stamp": STAMP})
    ready = waiting_for_path_step(feedback, 1.0, 20.0, 2)
    assert ready.state is MissionState.FOLLOWING_PATH
    assert ready.reason == "path to waypoint 2"
    feedback.gave_up = "no route"
    assert waiting_for_path_step(feedback, 1.0, 20.0, 2).reason == (
        "no path to waypoint 2: no route"
    )


def test_following_decisions_in_priority_order():
    feedback = feedback_for_goal()
    assert following_step(feedback, 1.0, 120.0, 1.0, 0.2, 0) == STAY
    assert following_step(feedback, 1.0, 120.0, None, 0.2, 0) == STAY
    holding = following_step(feedback, 1.0, 120.0, 0.15, 0.2, 0)
    assert holding.state is MissionState.HOLDING_AT_WAYPOINT
    feedback.blocked = True
    assert following_step(feedback, 1.0, 120.0, 0.15, 0.2, 0).state is MissionState.REPLANNING
    feedback.gave_up = "no path"
    assert following_step(feedback, 1.0, 120.0, 0.15, 0.2, 0).reason == "planner gave up: no path"
    late = following_step(feedback, 121.0, 120.0, 0.15, 0.2, 3)
    assert late.kind is StepKind.FAIL
    assert late.reason == "waypoint 3 not reached in time"


def test_replanning_decisions():
    feedback = feedback_for_goal()
    feedback.await_new_plan()
    assert replanning_step(feedback, 3.0, 15.0) == STAY
    assert replanning_step(feedback, 15.5, 15.0).reason == "no route update after blocking"
    feedback.on_plan_info({"goal_stamp": STAMP})
    assert replanning_step(feedback, 3.0, 15.0).state is MissionState.FOLLOWING_PATH
    feedback.gave_up = "timeout"
    assert replanning_step(feedback, 3.0, 15.0).kind is StepKind.FAIL


def concluded(error_position, targets=((0.0, 0.0), (5.0, 0.0)), attempts=1):
    progress = MissionProgress(list(targets), 0.2, 0.0, attempts)
    return progress, progress.conclude_hold(error_position)


def test_hold_steps_and_waypoint_payloads():
    progress, result = concluded((0.1, 0.0))
    payload = waypoint_result_payload(result, progress.current_index, 1.49)
    assert payload["leg"] == 0
    assert payload["index"] == 0
    assert payload["within_tolerance"]
    assert payload["height"] == 1.49
    step = hold_step(result, payload["leg"])
    assert step.state is MissionState.WAITING_FOR_PATH
    assert step.reason == "waypoint 0 recorded, error 0.100 m"

    progress, result = concluded((0.5, 0.0))
    payload = waypoint_result_payload(result, progress.current_index, None)
    assert result.outcome is HoldOutcome.REAPPROACH
    assert "index" not in payload
    assert hold_step(result, payload["leg"]).reason == "drifted to 0.500 m, approaching again"

    complete = HoldResult(HoldOutcome.ROUTE_COMPLETE, 0.05, None)
    assert hold_step(complete, 4).state is MissionState.LANDING


def test_landing_outcome_reports_waypoint_errors():
    assert landing_outcome(True).reason == "all waypoints reached, landed"
    assert landing_outcome(False).state is MissionState.FINISHED
    assert "errors" in landing_outcome(False).reason


def test_takeoff_needs_stable_altitude():
    monitor = TakeoffMonitor(1.5, 0.9, 2.0)
    assert not monitor.update(None, 0.0)
    assert not monitor.update(1.0, 0.0)
    assert not monitor.update(1.4, 1.0)
    assert not monitor.update(1.3, 2.0)
    assert not monitor.update(1.4, 3.0)
    assert monitor.update(1.5, 5.0)


@pytest.mark.parametrize("altitude, ratio", [(0.0, 0.9), (1.5, 0.0), (1.5, 1.2)])
def test_takeoff_monitor_rejects_bad_settings(altitude, ratio):
    with pytest.raises(ValueError):
        TakeoffMonitor(altitude, ratio, 1.0)


def test_landing_is_confirmed_after_settle_time_on_ground():
    detector = LandingDetector(1.0)
    assert not detector.update(None, 0.0)
    assert not detector.update(True, 1.0)
    assert not detector.update(False, 2.0)
    assert not detector.update(True, 2.5)
    assert not detector.update(False, 3.0)
    assert detector.update(False, 4.0)
    with pytest.raises(ValueError):
        LandingDetector(-1.0)


def test_state_payload_contains_mission_context():
    payload = mission_state_payload(
        MissionState.FOLLOWING_PATH, "go", "t2_route", 1, 5, (1.0, 2.0), (0.0, 0.0), 0.2
    )
    assert payload == {
        "state": "following_path",
        "reason": "go",
        "scenario": "t2_route",
        "leg": 1,
        "legs": 5,
        "target": (1.0, 2.0),
        "start": (0.0, 0.0),
        "tolerance": 0.2,
    }
