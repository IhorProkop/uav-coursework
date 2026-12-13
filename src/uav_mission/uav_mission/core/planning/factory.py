import math
from dataclasses import dataclass
from typing import Callable, Dict, Tuple

from .grid_search import BestFirstGridPlanner
from .heuristics import NO_HEURISTIC, Heuristic, heuristic_by_name, zero
from .neighborhood import Neighborhood, neighborhood_for
from .planner import PathPlanner

ASTAR = "astar"
WEIGHTED_ASTAR = "weighted_astar"
DIJKSTRA = "dijkstra"

ALLOWED_HEURISTICS: Dict[int, Tuple[str, ...]] = {
    4: ("manhattan",),
    8: ("diagonal", "euclidean"),
}


class PlannerConfigurationError(ValueError):
    pass


@dataclass(frozen=True)
class PlannerSettings:
    algorithm: str = ASTAR
    heuristic: str = "manhattan"
    connectivity: int = 4
    heuristic_weight: float = 1.0


PlannerBuilder = Callable[[PlannerSettings], PathPlanner]


def _neighborhood(settings: PlannerSettings) -> Neighborhood:
    try:
        return neighborhood_for(settings.connectivity)
    except ValueError as error:
        raise PlannerConfigurationError(str(error)) from None


def _informed_heuristic(settings: PlannerSettings) -> Heuristic:
    allowed = ALLOWED_HEURISTICS[_neighborhood(settings).connectivity]
    if settings.heuristic not in allowed:
        raise PlannerConfigurationError(
            f"heuristic '{settings.heuristic}' is not allowed for a "
            f"{settings.connectivity}-connected grid, expected one of {allowed}"
        )
    return heuristic_by_name(settings.heuristic)


def _build_astar(settings: PlannerSettings) -> PathPlanner:
    if not math.isclose(settings.heuristic_weight, 1.0):
        raise PlannerConfigurationError("A* requires heuristic weight 1.0")
    return BestFirstGridPlanner(
        ASTAR, _neighborhood(settings), _informed_heuristic(settings), 1.0
    )


def _build_weighted_astar(settings: PlannerSettings) -> PathPlanner:
    if settings.heuristic_weight <= 1.0:
        raise PlannerConfigurationError("Weighted A* requires heuristic weight above 1.0")
    return BestFirstGridPlanner(
        WEIGHTED_ASTAR,
        _neighborhood(settings),
        _informed_heuristic(settings),
        settings.heuristic_weight,
    )


def _build_dijkstra(settings: PlannerSettings) -> PathPlanner:
    if settings.heuristic != NO_HEURISTIC:
        raise PlannerConfigurationError("Dijkstra does not use a heuristic, expected 'none'")
    return BestFirstGridPlanner(DIJKSTRA, _neighborhood(settings), zero, 0.0)


_BUILDERS: Dict[str, PlannerBuilder] = {
    ASTAR: _build_astar,
    WEIGHTED_ASTAR: _build_weighted_astar,
    DIJKSTRA: _build_dijkstra,
}


def register_planner(algorithm: str, builder: PlannerBuilder) -> None:
    _BUILDERS[algorithm] = builder


def available_planners() -> Tuple[str, ...]:
    return tuple(sorted(_BUILDERS))


def create_planner(settings: PlannerSettings) -> PathPlanner:
    try:
        builder = _BUILDERS[settings.algorithm]
    except KeyError:
        raise PlannerConfigurationError(
            f"unknown planning algorithm '{settings.algorithm}', "
            f"available: {available_planners()}"
        ) from None
    return builder(settings)
