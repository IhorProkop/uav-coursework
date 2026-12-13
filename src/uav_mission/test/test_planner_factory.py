import pytest

from uav_mission.core.planning import (
    PlannerConfigurationError,
    PlannerSettings,
    available_planners,
    create_planner,
    register_planner,
)
from uav_mission.core.planning import factory
from uav_mission.core.planning.planner import PathPlanner, PlanResult


@pytest.mark.parametrize(
    "settings, name, connectivity, weight",
    [
        (PlannerSettings("astar", "manhattan", 4, 1.0), "astar", 4, 1.0),
        (PlannerSettings("astar", "diagonal", 8, 1.0), "astar", 8, 1.0),
        (PlannerSettings("weighted_astar", "diagonal", 8, 1.5), "weighted_astar", 8, 1.5),
        (PlannerSettings("dijkstra", "none", 8, 0.0), "dijkstra", 8, 0.0),
    ],
)
def test_planner_is_created_for_each_assignment_variant(settings, name, connectivity, weight):
    planner = create_planner(settings)
    assert planner.name == name
    assert planner.neighborhood.connectivity == connectivity
    assert planner.heuristic_weight == weight


def test_default_settings_describe_astar_with_manhattan_heuristic():
    planner = create_planner(PlannerSettings())
    assert planner.name == "astar"
    assert planner.neighborhood.connectivity == 4


def test_standard_algorithms_are_available():
    assert {"astar", "weighted_astar", "dijkstra"} <= set(available_planners())


@pytest.mark.parametrize(
    "settings",
    [
        PlannerSettings("astar", "diagonal", 4, 1.0),
        PlannerSettings("astar", "euclidean", 4, 1.0),
        PlannerSettings("astar", "manhattan", 8, 1.0),
        PlannerSettings("astar", "none", 4, 1.0),
        PlannerSettings("astar", "manhattan", 4, 1.5),
        PlannerSettings("astar", "manhattan", 6, 1.0),
        PlannerSettings("weighted_astar", "diagonal", 8, 1.0),
        PlannerSettings("weighted_astar", "diagonal", 8, 0.5),
        PlannerSettings("weighted_astar", "manhattan", 8, 1.5),
        PlannerSettings("dijkstra", "manhattan", 4, 0.0),
        PlannerSettings("dijkstra", "none", 5, 0.0),
        PlannerSettings("rrt", "manhattan", 4, 1.0),
    ],
)
def test_inconsistent_settings_are_rejected(settings):
    with pytest.raises(PlannerConfigurationError):
        create_planner(settings)


def test_custom_planner_can_be_registered_without_changing_existing_code(make_grid, monkeypatch):
    class StraightRowPlanner(PathPlanner):
        @property
        def name(self):
            return "straight_row"

        def plan(self, grid, start, goal):
            cells = tuple((start[0], col) for col in range(start[1], goal[1] + 1))
            return PlanResult(cells, float(len(cells) - 1), len(cells), 0.0, len(cells) - 1, 0)

    monkeypatch.setattr(factory, "_BUILDERS", dict(factory._BUILDERS))
    register_planner("straight_row", lambda settings: StraightRowPlanner())

    planner = create_planner(PlannerSettings("straight_row", "none", 4, 0.0))
    result = planner.plan(make_grid(["...."]), (0, 0), (0, 3))

    assert "straight_row" in available_planners()
    assert result.cells == ((0, 0), (0, 1), (0, 2), (0, 3))
