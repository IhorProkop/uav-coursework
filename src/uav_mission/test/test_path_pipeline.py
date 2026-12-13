import pytest

from uav_mission.core.geometry import distance, polyline_length
from uav_mission.core.path_pipeline import (
    PathPlanningPipeline,
    PipelineSettings,
    UnsafePathError,
)
from uav_mission.core.path_processing import SmoothingMode, segment_is_clear
from uav_mission.core.planning import (
    CellOutsideMapError,
    GoalBlockedError,
    NoPathError,
    PlannerSettings,
    StartBlockedError,
    create_planner,
)
from uav_mission.core.planning.planner import PathPlanner, PlanResult

ASTAR_4 = PlannerSettings("astar", "manhattan", 4, 1.0)
PARTITION = (4.0, 0.0, 4.1, 3.5)


def pipeline(margin=0.5, mode=SmoothingMode.UNTIL_STABLE, settings=ASTAR_4, **options):
    return PathPlanningPipeline(
        create_planner(settings), PipelineSettings(margin, mode, **options)
    )


def test_path_starts_and_ends_at_exact_requested_points(make_room):
    grid_map = make_room(6.0, 4.0)
    start, goal = (1.02, 1.03), (4.97, 2.91)
    planned = pipeline().plan(grid_map, start, goal)
    assert planned.points[0] == start
    assert planned.points[-1] == goal


def test_stable_smoothing_gives_straight_line_in_open_room(make_room):
    grid_map = make_room(6.0, 4.0)
    start, goal = (1.0, 1.0), (5.0, 3.0)
    planned = pipeline().plan(grid_map, start, goal)
    assert len(planned.points) == 2
    assert planned.turns == 0
    assert planned.length == pytest.approx(distance(start, goal))


def test_smoothing_modes_shorten_path_step_by_step(make_room):
    grid_map = make_room(8.0, 5.0, walls=[PARTITION])
    start, goal = (1.5, 1.0), (6.5, 1.2)
    raw = pipeline(mode=SmoothingMode.OFF).plan(grid_map, start, goal)
    single = pipeline(mode=SmoothingMode.SINGLE_PASS).plan(grid_map, start, goal)
    stable = pipeline(mode=SmoothingMode.UNTIL_STABLE).plan(grid_map, start, goal)
    assert raw.smoothing_passes == 0
    assert single.smoothing_passes == 1
    assert stable.smoothing_passes > 1
    assert stable.length <= single.length <= raw.length
    assert stable.turns <= single.turns <= raw.turns
    assert stable.length < raw.length


def test_path_keeps_safety_margin_from_partition_wall(make_room):
    grid_map = make_room(8.0, 5.0, walls=[PARTITION])
    planner = pipeline(margin=0.5)
    planned = planner.plan(grid_map, (1.5, 1.0), (6.5, 1.2))
    grid = planner.build_grid(grid_map)
    for start, end in zip(planned.points, planned.points[1:]):
        assert segment_is_clear(grid, start, end)
    assert max(point[1] for point in planned.points) > 3.5 + 0.5
    assert planned.length > distance((1.5, 1.0), (6.5, 1.2))


def test_larger_margin_gives_longer_detour(make_room):
    grid_map = make_room(8.0, 5.0, walls=[PARTITION])
    narrow = pipeline(margin=0.3).plan(grid_map, (1.5, 1.0), (6.5, 1.2))
    wide = pipeline(margin=0.6).plan(grid_map, (1.5, 1.0), (6.5, 1.2))
    assert wide.length > narrow.length


def test_margin_that_closes_passage_gives_no_path(make_room):
    grid_map = make_room(8.0, 5.0, walls=[PARTITION])
    with pytest.raises(NoPathError):
        pipeline(margin=0.8).plan(grid_map, (1.5, 1.0), (6.5, 1.2))


def test_search_statistics_are_consistent(make_room):
    grid_map = make_room(8.0, 5.0, walls=[PARTITION])
    planned = pipeline().plan(grid_map, (1.5, 1.0), (6.5, 1.2))
    assert len(planned.cells) == planned.orthogonal_moves + planned.diagonal_moves + 1
    assert planned.diagonal_moves == 0
    assert planned.expanded_cells >= len(planned.cells)
    assert planned.length == pytest.approx(polyline_length(planned.points))
    assert 0.0 <= planned.search_time_ms <= planned.total_time_ms
    assert not planned.escaped_from_blocked_start


def test_start_and_goal_in_same_cell_give_two_point_path(make_room):
    grid_map = make_room(6.0, 4.0)
    planned = pipeline().plan(grid_map, (2.01, 2.01), (2.04, 2.03))
    assert planned.points == ((2.01, 2.01), (2.04, 2.03))
    assert planned.length == pytest.approx(distance((2.01, 2.01), (2.04, 2.03)))


def test_start_inside_safety_zone_escapes_to_nearest_free_cell(make_room):
    grid_map = make_room(6.0, 4.0)
    start, goal = (0.35, 2.0), (5.0, 2.0)
    planner = pipeline(margin=0.5, start_escape_distance=0.5)
    planned = planner.plan(grid_map, start, goal)
    grid = planner.build_grid(grid_map)
    assert planned.escaped_from_blocked_start
    assert planned.points[0] == start
    assert planned.points[-1] == goal
    assert grid.is_traversable(grid_map.world_to_cell(*planned.points[1]))
    assert distance(start, planned.points[1]) <= 0.5


def test_start_too_deep_inside_safety_zone_is_rejected(make_room):
    grid_map = make_room(6.0, 4.0)
    with pytest.raises(StartBlockedError):
        pipeline(margin=0.5, start_escape_distance=0.1).plan(grid_map, (0.1, 2.0), (5.0, 2.0))


def test_goal_inside_safety_zone_is_rejected(make_room):
    grid_map = make_room(6.0, 4.0)
    with pytest.raises(GoalBlockedError):
        pipeline(margin=0.5).plan(grid_map, (3.0, 2.0), (5.8, 2.0))


@pytest.mark.parametrize("start, goal", [((-1.0, 2.0), (3.0, 2.0)), ((3.0, 2.0), (3.0, 9.0))])
def test_points_outside_map_are_rejected(make_room, start, goal):
    grid_map = make_room(6.0, 4.0)
    with pytest.raises(CellOutsideMapError):
        pipeline().plan(grid_map, start, goal)


def test_prebuilt_grid_is_reused(make_room, place_box):
    grid_map = make_room(8.0, 5.0)
    planner = pipeline()
    grid = planner.build_grid(grid_map)
    place_box(grid_map, 4.0, 0.0, 4.1, 3.5)
    planned = planner.plan(grid_map, (1.5, 1.0), (6.5, 1.2), grid=grid)
    assert len(planned.points) == 2


def test_grid_can_be_built_with_different_margin(make_room):
    grid_map = make_room(6.0, 4.0)
    planner = pipeline(margin=0.5)
    assert not planner.build_grid(grid_map).is_traversable(grid_map.world_to_cell(0.4, 2.0))
    assert planner.build_grid(grid_map, 0.2).is_traversable(grid_map.world_to_cell(0.4, 2.0))


def test_pipeline_exposes_planner_and_settings():
    planner = pipeline(margin=0.6)
    assert planner.planner.name == "astar"
    assert planner.settings.safety_margin == 0.6


@pytest.mark.parametrize(
    "settings",
    [
        PlannerSettings("astar", "diagonal", 8, 1.0),
        PlannerSettings("weighted_astar", "diagonal", 8, 1.5),
        PlannerSettings("dijkstra", "none", 8, 0.0),
    ],
)
def test_planner_can_be_replaced_without_changing_pipeline(make_room, settings):
    grid_map = make_room(8.0, 5.0, walls=[PARTITION])
    planner = pipeline(settings=settings)
    planned = planner.plan(grid_map, (1.5, 1.0), (6.5, 1.2))
    grid = planner.build_grid(grid_map)
    assert planned.points[0] == (1.5, 1.0)
    assert planned.points[-1] == (6.5, 1.2)
    assert all(segment_is_clear(grid, a, b) for a, b in zip(planned.points, planned.points[1:]))


def test_path_from_faulty_planner_that_crosses_safety_zone_is_rejected(make_room):
    class WallCrossingPlanner(PathPlanner):
        @property
        def name(self):
            return "wall_crossing"

        def plan(self, grid, start, goal):
            return PlanResult((start, goal), 1.0, 2, 0.0, 1, 0)

    grid_map = make_room(8.0, 5.0, walls=[PARTITION])
    faulty = PathPlanningPipeline(WallCrossingPlanner(), PipelineSettings(0.5))
    with pytest.raises(UnsafePathError):
        faulty.plan(grid_map, (1.5, 1.0), (6.5, 1.2))


def test_tracking_allowance_moves_path_further_from_obstacles(make_room, place_box):
    grid_map = make_room(8.0, 5.0, resolution=0.05)
    place_box(grid_map, 3.8, 1.8, 4.2, 2.2)
    start, goal = (1.0, 2.0), (7.0, 2.0)
    plain = pipeline(margin=0.6).plan(grid_map, start, goal)
    widened = pipeline(margin=0.6, tracking_allowance=0.1).plan(grid_map, start, goal)

    def closest_vertex(points):
        return min(
            max(abs(x - 4.0) - 0.2, 0.0) ** 2 + max(abs(y - 2.0) - 0.2, 0.0) ** 2
            for x, y in points
        ) ** 0.5

    assert closest_vertex(plain.points) >= 0.6
    assert closest_vertex(widened.points) >= 0.7
    assert widened.length > plain.length


def test_escape_reports_start_clearance_and_escape_length(make_room):
    grid_map = make_room(6.0, 4.0)
    start = (0.35, 2.0)
    planned = pipeline(margin=0.5, start_escape_distance=0.5).plan(grid_map, start, (5.0, 2.0))
    assert planned.escaped_from_blocked_start
    assert planned.start_clearance == pytest.approx(0.3)
    assert planned.escape_length == pytest.approx(distance(start, planned.points[1]))
    assert 0.0 < planned.escape_length <= 0.5


def test_path_from_free_start_has_no_escape(make_room):
    grid_map = make_room(6.0, 4.0)
    planned = pipeline(margin=0.5).plan(grid_map, (3.0, 2.0), (5.0, 2.0))
    assert not planned.escaped_from_blocked_start
    assert planned.escape_length == 0.0
    assert planned.start_clearance is None


def test_escape_never_crosses_an_obstacle(make_map):
    rows = ["###...#.......", "###...#.......", "###...#.......", "###...#......."]
    grid_map = make_map(rows, resolution=0.1)
    planner = pipeline(margin=0.15, start_escape_distance=0.6)
    with pytest.raises(StartBlockedError):
        planner.plan(grid_map, (0.45, 0.15), (1.25, 0.15))
    grid = planner.build_grid(grid_map)
    assert grid.is_traversable(grid_map.world_to_cell(0.95, 0.15))
