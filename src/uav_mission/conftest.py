import numpy as np
import pytest

from uav_mission.core.grid_map import FREE_VALUE, OCCUPIED_VALUE, UNKNOWN_VALUE, GridMap
from uav_mission.core.planning_grid import build_planning_grid

_SYMBOLS = {".": FREE_VALUE, "#": OCCUPIED_VALUE, "?": UNKNOWN_VALUE}


def grid_map_from_rows(rows, resolution=1.0, origin_x=0.0, origin_y=0.0):
    data = np.array([[_SYMBOLS[symbol] for symbol in row] for row in rows])
    return GridMap(data, resolution, origin_x, origin_y)


def room_map(width_m, height_m, resolution=0.05, walls=()):
    cols = int(round(width_m / resolution))
    rows = int(round(height_m / resolution))
    data = np.zeros((rows, cols), dtype=int)
    data[0, :] = OCCUPIED_VALUE
    data[-1, :] = OCCUPIED_VALUE
    data[:, 0] = OCCUPIED_VALUE
    data[:, -1] = OCCUPIED_VALUE
    grid_map = GridMap(data, resolution, 0.0, 0.0)
    for wall in walls:
        add_box(grid_map, *wall)
    return grid_map


def add_box(grid_map, x_min, y_min, x_max, y_max):
    first_row, first_col = grid_map.world_to_cell(x_min, y_min)
    last_row, last_col = grid_map.world_to_cell(x_max, y_max)
    rows = slice(first_row, last_row + 1)
    cols = slice(first_col, last_col + 1)
    grid_map.data[rows, cols] = OCCUPIED_VALUE


class FakeClock:
    def __init__(self, now=0.0):
        self.now = now

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


@pytest.fixture
def make_map():
    return grid_map_from_rows


@pytest.fixture
def make_grid():
    def _make(rows, margin=0.0, resolution=1.0, unknown_cost_factor=3.0, allow_unknown=True):
        grid_map = grid_map_from_rows(rows, resolution)
        return build_planning_grid(grid_map, margin, unknown_cost_factor, allow_unknown)

    return _make


@pytest.fixture
def make_room():
    return room_map


@pytest.fixture
def place_box():
    return add_box


@pytest.fixture
def clock():
    return FakeClock()


TELEMETRY_HEADER = (
    "time_s",
    "state",
    "leg",
    "x_map",
    "y_map",
    "height",
    "x_world",
    "y_world",
    "speed_actual",
    "vx_command",
    "vy_command",
    "vz_command",
    "safety_level",
    "min_range",
)


def flight_telemetry(points, start_time=0.0, step=1.0, state="following_path"):
    rows = []
    for index, (x, y) in enumerate(points):
        rows.append(
            [start_time + index * step, state, 0, x, y, 1.5, x + 8.4, y + 1.8, 0.5, 0.4, 0.3,
             0.0, "ok", 1.2]
        )
    return rows


def write_run(root, scenario, run_id, metrics=None, events=(), telemetry=(), **summary):
    from uav_mission.core.run_report import append_event, write_summary, write_telemetry

    directory = root / scenario / run_id
    content = {
        "scenario": scenario,
        "run_id": run_id,
        "final_state": "finished",
        "flight_performed": True,
        "parameters": {
            "motion.speed_limit": 0.6,
            "planning.safety_margin": 0.6,
            "safety.critical_distance": 0.3,
        },
        "metrics": dict(
            {
                "success": True,
                "waypoint_errors_m": [0.1, 0.12],
                "waypoint_error_mean_m": 0.11,
                "waypoint_error_max_m": 0.12,
                "mission_duration_s": 50.0,
                "planned_path_length_m": 13.1,
                "travelled_distance_m": 12.8,
                "planning_time_mean_ms": 15.0,
                "expanded_cells": 340,
                "replans": 0,
                "min_obstacle_distance_m": 1.1,
            },
            **(metrics or {}),
        ),
    }
    content.update(summary)
    write_summary(directory, content)
    for event in events:
        append_event(directory, event)
    write_telemetry(directory, TELEMETRY_HEADER, list(telemetry))
    return directory


@pytest.fixture
def run_writer():
    return write_run


@pytest.fixture
def telemetry_rows():
    return flight_telemetry
