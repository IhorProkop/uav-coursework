MIN_SAFETY_MARGIN_M = 0.3
MIN_SPEED_LIMIT_MPS = 0.3
MAX_SPEED_LIMIT_MPS = 1.0


class ParameterError(ValueError):
    pass


def validated_safety_margin(value: float) -> float:
    if value < MIN_SAFETY_MARGIN_M:
        raise ParameterError(
            f"safety margin {value} m is below the allowed minimum {MIN_SAFETY_MARGIN_M} m"
        )
    return float(value)


def validated_speed_limit(value: float) -> float:
    if not MIN_SPEED_LIMIT_MPS <= value <= MAX_SPEED_LIMIT_MPS:
        raise ParameterError(
            f"speed limit {value} m/s is outside the allowed range "
            f"[{MIN_SPEED_LIMIT_MPS}, {MAX_SPEED_LIMIT_MPS}] m/s"
        )
    return float(value)


def validated_waypoint_tolerance(value: float) -> float:
    if value <= 0.0:
        raise ParameterError(f"waypoint tolerance {value} m must be positive")
    return float(value)


def validated_tracking_allowance(value: float) -> float:
    if value < 0.0:
        raise ParameterError(f"tracking allowance {value} m must not be negative")
    return float(value)
