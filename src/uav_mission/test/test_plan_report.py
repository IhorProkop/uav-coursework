import pytest

from uav_mission.core.path_pipeline import PathPlanningPipeline, PipelineSettings
from uav_mission.core.path_processing import SmoothingMode
from uav_mission.core.plan_report import (
    escape_description,
    margin_escape_event,
    occupancy_values,
    plan_info_payload,
)
from uav_mission.core.planning import PlannerSettings, create_planner

SETTINGS = PipelineSettings(0.5, SmoothingMode.UNTIL_STABLE, tracking_allowance=0.1)


def planned_from(make_room, start):
    pipeline = PathPlanningPipeline(
        create_planner(PlannerSettings("astar", "manhattan", 4, 1.0)), SETTINGS
    )
    grid_map = make_room(6.0, 4.0, resolution=0.05)
    return pipeline.plan(grid_map, start, (5.0, 2.0))


def info_for(planned, reason=None):
    return plan_info_payload(
        planned, SETTINGS, (5.0, 2.0), [1, 2], 3, reason, (0.4, 2.0), 12.5, "astar"
    )


def test_initial_plan_info(make_room):
    planned = planned_from(make_room, (2.0, 2.0))
    info = info_for(planned)
    assert not info["is_replan"]
    assert info["reason"] == "new goal"
    assert info["planned_length_m"] == planned.length
    assert info["planning_time_ms"] == 12.5
    assert info["grid_cells"] == len(planned.cells)
    assert info["safety_margin_m"] == 0.5
    assert info["inflation_radius_m"] == pytest.approx(0.6)
    assert info["escape_length_m"] == 0.0
    assert margin_escape_event(info) is None


def test_replan_from_inside_margin_produces_escape_event(make_room):
    planned = planned_from(make_room, (0.4, 2.0))
    info = info_for(planned, "path blocked at (1, 2)")
    assert info["is_replan"]
    assert info["reason"] == "path blocked at (1, 2)"
    event = margin_escape_event(info)
    assert event["event"] == "safety_margin_escape"
    assert event["inside_safety_margin"]
    assert event["start_clearance_m"] == pytest.approx(0.35)
    assert event["escape_to"] == planned.points[1]
    text = escape_description(event)
    assert "start clearance 0.35 m" in text
    assert "planning zone 0.60 m" in text


def test_escape_description_without_clearance():
    event = {
        "start_clearance_m": None,
        "safety_margin_m": 0.6,
        "inflation_radius_m": 0.7,
        "escape_length_m": 0.2,
    }
    assert "unknown" in escape_description(event)
    event.update(escaped_from_blocked_start=True, points=[(0, 0), (1, 0)])
    assert not margin_escape_event(event)["inside_safety_margin"]


def test_occupancy_values_mark_blocked_unknown_and_free(make_grid):
    grid = make_grid(["#..", "..?"], margin=0.0)
    assert occupancy_values(grid) == [100, 0, 0, 0, 0, -1]
