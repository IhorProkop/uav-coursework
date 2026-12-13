from pathlib import Path
from typing import Dict

import numpy as np

from .grid_map import FREE_VALUE, OCCUPIED_VALUE, UNKNOWN_VALUE, GridMap

MAP_IMAGE = "map.pgm"
MAP_METADATA = "map.yaml"
PIXEL_FREE = 254
PIXEL_OCCUPIED = 0
PIXEL_UNKNOWN = 205


def map_pixels(grid_map: GridMap) -> np.ndarray:
    pixels = np.full(grid_map.data.shape, PIXEL_FREE, dtype=np.uint8)
    pixels[grid_map.unknown_mask()] = PIXEL_UNKNOWN
    pixels[grid_map.occupied_mask()] = PIXEL_OCCUPIED
    return np.flipud(pixels)


def save_map(directory: Path, grid_map: GridMap) -> Dict[str, object]:
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    pixels = map_pixels(grid_map)
    header = f"P5\n{grid_map.width} {grid_map.height}\n255\n".encode("ascii")
    (directory / MAP_IMAGE).write_bytes(header + pixels.tobytes())
    metadata = {
        "image": MAP_IMAGE,
        "resolution": grid_map.resolution,
        "origin": [grid_map.origin_x, grid_map.origin_y, 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    lines = [
        f"image: {MAP_IMAGE}",
        f"resolution: {grid_map.resolution}",
        f"origin: [{grid_map.origin_x}, {grid_map.origin_y}, 0.0]",
        "negate: 0",
        "occupied_thresh: 0.65",
        "free_thresh: 0.25",
    ]
    (directory / MAP_METADATA).write_text("\n".join(lines) + "\n", encoding="utf-8")
    return metadata


def _read_pgm(path: Path) -> np.ndarray:
    content = path.read_bytes()
    fields = []
    position = 0
    while len(fields) < 4:
        while content[position:position + 1].isspace():
            position += 1
        end = position
        while not content[end:end + 1].isspace():
            end += 1
        fields.append(content[position:end])
        position = end
    if fields[0] != b"P5":
        raise ValueError("only binary PGM maps are supported")
    width, height = int(fields[1]), int(fields[2])
    pixels = np.frombuffer(content[position + 1:position + 1 + width * height], dtype=np.uint8)
    return pixels.reshape((height, width))


def load_map(directory: Path) -> GridMap:
    directory = Path(directory)
    metadata = {}
    for line in (directory / MAP_METADATA).read_text(encoding="utf-8").splitlines():
        key, _, value = line.partition(":")
        metadata[key.strip()] = value.strip()
    origin = [float(item) for item in metadata["origin"].strip("[]").split(",")]
    pixels = np.flipud(_read_pgm(directory / metadata["image"]))
    data = np.full(pixels.shape, FREE_VALUE, dtype=np.int16)
    data[pixels == PIXEL_UNKNOWN] = UNKNOWN_VALUE
    data[pixels == PIXEL_OCCUPIED] = OCCUPIED_VALUE
    return GridMap(data, float(metadata["resolution"]), origin[0], origin[1])
