import math
from typing import Optional, Sequence

from .geometry import normalize_angle


def _is_valid(value: float, range_min: float, range_max: float) -> bool:
    return math.isfinite(value) and range_min <= value <= range_max


def min_valid_range(
    ranges: Sequence[float], range_min: float, range_max: float
) -> Optional[float]:
    valid = [value for value in ranges if _is_valid(value, range_min, range_max)]
    return min(valid) if valid else None


def min_range_in_sector(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    sector_center: float,
    sector_half_width: float,
) -> Optional[float]:
    closest: Optional[float] = None
    for index, value in enumerate(ranges):
        if not _is_valid(value, range_min, range_max):
            continue
        beam_angle = angle_min + index * angle_increment
        if abs(normalize_angle(beam_angle - sector_center)) > sector_half_width:
            continue
        if closest is None or value < closest:
            closest = value
    return closest
