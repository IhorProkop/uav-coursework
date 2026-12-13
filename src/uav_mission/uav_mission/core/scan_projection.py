import math
from typing import List, Sequence

from .frames import RigidTransform
from .geometry import Point

NO_RETURN_MARGIN = 1e-3


def scan_hit_points(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    sensor_in_map: RigidTransform,
    max_distance: float,
) -> List[Point]:
    limit = min(max_distance, range_max - NO_RETURN_MARGIN)
    points: List[Point] = []
    for index, value in enumerate(ranges):
        if not math.isfinite(value) or value < range_min or value > limit:
            continue
        angle = angle_min + index * angle_increment
        local = (value * math.cos(angle), value * math.sin(angle), 0.0)
        x, y, _ = sensor_in_map.apply_to_point(local)
        points.append((x, y))
    return points
