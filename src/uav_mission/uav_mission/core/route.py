from dataclasses import dataclass
from typing import List, Sequence, Tuple

from .geometry import Point

MIN_WAYPOINT_COUNT = 4


class RouteError(ValueError):
    pass


@dataclass(frozen=True)
class RouteOffset:
    dx: float
    dy: float


@dataclass(frozen=True)
class Route:
    code: str
    offsets: Tuple[RouteOffset, ...]

    def __post_init__(self):
        if len(self.offsets) < MIN_WAYPOINT_COUNT:
            raise RouteError(
                f"route '{self.code}' has {len(self.offsets)} waypoints, "
                f"at least {MIN_WAYPOINT_COUNT} are required"
            )

    def targets_from(self, start: Point) -> List[Point]:
        return [(start[0] - offset.dx, start[1] - offset.dy) for offset in self.offsets]


def route_from_axes(code: str, offsets_x: Sequence[float], offsets_y: Sequence[float]) -> Route:
    if len(offsets_x) != len(offsets_y):
        raise RouteError(
            f"route '{code}' has {len(offsets_x)} x offsets and {len(offsets_y)} y offsets"
        )
    offsets = tuple(RouteOffset(float(dx), float(dy)) for dx, dy in zip(offsets_x, offsets_y))
    return Route(code, offsets)
