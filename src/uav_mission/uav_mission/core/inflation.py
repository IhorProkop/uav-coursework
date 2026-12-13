import math

import numpy as np


def margin_to_cells(margin: float, resolution: float) -> int:
    if margin < 0.0:
        raise ValueError("safety margin must not be negative")
    if resolution <= 0.0:
        raise ValueError("resolution must be positive")
    return int(math.ceil(margin / resolution - 1e-9))


def _dilate_rows(mask: np.ndarray, half_width: int) -> np.ndarray:
    if half_width == 0:
        return mask
    window = 2 * half_width + 1
    padded = np.pad(mask.astype(np.int32), ((0, 0), (half_width + 1, half_width)))
    cumulative = np.cumsum(padded, axis=1)
    return (cumulative[:, window:] - cumulative[:, :-window]) > 0


def inflate_mask(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    if radius_cells < 0:
        raise ValueError("inflation radius must not be negative")
    source = np.asarray(mask, dtype=bool)
    if radius_cells == 0 or not source.any():
        return source.copy()
    height = source.shape[0]
    inflated = np.zeros_like(source)
    for row_shift in range(-radius_cells, radius_cells + 1):
        half_width = int(math.floor(math.sqrt(radius_cells**2 - row_shift**2) + 1e-9))
        dilated = _dilate_rows(source, half_width)
        if row_shift >= 0:
            inflated[row_shift:, :] |= dilated[: height - row_shift, :]
        else:
            inflated[:row_shift, :] |= dilated[-row_shift:, :]
    return inflated
