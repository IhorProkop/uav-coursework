import pytest

from uav_mission.core.geometry import distance
from uav_mission.core.path_pipeline import PathPlanningPipeline, PipelineSettings
from uav_mission.core.path_processing import SmoothingMode
from uav_mission.core.path_tracking import PathTracker
from uav_mission.core.path_validation import first_blocked_segment, path_is_clear
from uav_mission.core.planning import PlannerSettings, create_planner
from uav_mission.core.route import route_from_axes
from uav_mission.core.velocity import SpeedProfile, velocity_towards
from uav_mission.core.waypoint_tracker import WaypointTracker

ROOM_WIDTH = 10.8
ROOM_HEIGHT = 7.8
PARTITION = (5.9, 2.9, 6.1, 7.8)
START = (9.5, 2.4)
SAFETY_MARGIN = 0.6
SPEED_LIMIT = 0.6
TOLERANCE = 0.2

ROUTE = route_from_axes("R03", [4.6, 7.0, 8.2, 6.4, 4.6], [1.4, 0.5, -0.1, -1.4, -0.4])


def variant_pipeline(mode=SmoothingMode.UNTIL_STABLE):
    planner = create_planner(PlannerSettings("astar", "manhattan", 4, 1.0))
    return PathPlanningPipeline(planner, PipelineSettings(SAFETY_MARGIN, mode))


def fly_along(path_points, start, tolerance=TOLERANCE, time_step=0.1):
    tracker = PathTracker(path_points, 0.4)
    profile = SpeedProfile(SPEED_LIMIT, 0.1, 0.8)
    position = start
    goal = path_points[-1]
    travelled = 0.0
    for _ in range(5000):
        if distance(position, goal) <= tolerance:
            break
        tracker.update(position)
        speed = profile.speed_for_distance(tracker.remaining_length)
        velocity = velocity_towards(position, tracker.target_point(), speed)
        step = (velocity[0] * time_step, velocity[1] * time_step)
        travelled += distance((0.0, 0.0), step)
        position = (position[0] + step[0], position[1] + step[1])
    return position, travelled


def test_whole_route_is_planned_and_flown_leg_by_leg(make_room):
    grid_map = make_room(ROOM_WIDTH, ROOM_HEIGHT, walls=[PARTITION])
    pipeline = variant_pipeline()
    grid = pipeline.build_grid(grid_map)
    waypoints = WaypointTracker(ROUTE.targets_from(START), TOLERANCE)
    position = START

    while not waypoints.is_complete:
        target = waypoints.current_target
        planned = pipeline.plan(grid_map, position, target, grid=grid)
        assert path_is_clear(planned.points, grid)
        assert planned.length >= distance(position, target) - 1e-9
        position, _ = fly_along(planned.points, position)
        assert waypoints.is_reached(position)
        waypoints.confirm_reached(position)

    assert len(waypoints.records) == 5
    assert all(record.within_tolerance for record in waypoints.records)


@pytest.mark.parametrize("tolerance", [0.1, 0.2, 0.4])
def test_waypoint_error_stays_within_studied_tolerance(make_room, tolerance):
    grid_map = make_room(ROOM_WIDTH, ROOM_HEIGHT, walls=[PARTITION])
    pipeline = variant_pipeline()
    waypoints = WaypointTracker(ROUTE.targets_from(START), tolerance)
    planned = pipeline.plan(grid_map, START, waypoints.current_target)
    position, _ = fly_along(planned.points, START, tolerance)
    record = waypoints.confirm_reached(position)
    assert record.error <= tolerance


def test_obstacle_on_path_is_detected_and_avoided_by_replanning(make_room, place_box):
    grid_map = make_room(ROOM_WIDTH, ROOM_HEIGHT, walls=[PARTITION])
    pipeline = variant_pipeline()
    target = ROUTE.targets_from(START)[0]
    original = pipeline.plan(grid_map, START, target)
    assert first_blocked_segment(original.points, pipeline.build_grid(grid_map)) is None

    tracker = PathTracker(original.points, 0.4)
    position = tracker.point_at(0.25 * tracker.total_length)
    tracker.update(position)
    obstacle_center = tracker.point_at(0.6 * tracker.total_length)
    place_box(
        grid_map,
        obstacle_center[0] - 0.2,
        obstacle_center[1] - 0.2,
        obstacle_center[0] + 0.2,
        obstacle_center[1] + 0.2,
    )

    updated_grid = pipeline.build_grid(grid_map)
    assert first_blocked_segment(tracker.remaining_points(), updated_grid) is not None

    replanned = pipeline.plan(grid_map, position, target, grid=updated_grid)
    assert path_is_clear(replanned.points, updated_grid)
    assert replanned.points[0] == position
    assert replanned.points[-1] == target
    assert replanned.length > distance(position, target)
    assert all(distance(point, obstacle_center) > SAFETY_MARGIN for point in replanned.points)


def test_obstacle_behind_drone_does_not_trigger_replanning(make_room, place_box):
    grid_map = make_room(ROOM_WIDTH, ROOM_HEIGHT, walls=[PARTITION])
    pipeline = variant_pipeline()
    target = ROUTE.targets_from(START)[0]
    original = pipeline.plan(grid_map, START, target)

    tracker = PathTracker(original.points, 0.4)
    position = tracker.point_at(0.8 * tracker.total_length)
    tracker.update(position)
    passed_point = tracker.point_at(0.2 * tracker.total_length)
    place_box(
        grid_map,
        passed_point[0] - 0.1,
        passed_point[1] - 0.1,
        passed_point[0] + 0.1,
        passed_point[1] + 0.1,
    )

    updated_grid = pipeline.build_grid(grid_map)
    assert first_blocked_segment(original.points, updated_grid) is not None
    assert first_blocked_segment(tracker.remaining_points(), updated_grid) is None


def test_disabled_smoothing_gives_more_turns_for_the_same_leg(make_room):
    grid_map = make_room(ROOM_WIDTH, ROOM_HEIGHT, walls=[PARTITION])
    target = ROUTE.targets_from(START)[0]
    raw = variant_pipeline(SmoothingMode.OFF).plan(grid_map, START, target)
    smooth = variant_pipeline(SmoothingMode.UNTIL_STABLE).plan(grid_map, START, target)
    assert raw.turns > smooth.turns
    assert raw.length > smooth.length
    assert raw.expanded_cells == smooth.expanded_cells
