import math
from typing import Sequence, Tuple

import numpy as np

Quaternion = Tuple[float, float, float, float]
Vector3 = Tuple[float, float, float]

IDENTITY_QUATERNION: Quaternion = (0.0, 0.0, 0.0, 1.0)


def yaw_from_quaternion(quaternion: Quaternion) -> float:
    x, y, z, w = quaternion
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw: float) -> Quaternion:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def rotation_matrix(quaternion: Quaternion) -> np.ndarray:
    x, y, z, w = quaternion
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        raise ValueError("quaternion must not be zero")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )


class RigidTransform:
    def __init__(self, rotation: np.ndarray, translation: Sequence[float]):
        self.rotation = np.asarray(rotation, dtype=float).reshape((3, 3))
        self.translation = np.asarray(translation, dtype=float).reshape(3)

    @classmethod
    def identity(cls) -> "RigidTransform":
        return cls(np.eye(3), (0.0, 0.0, 0.0))

    @classmethod
    def from_pose(cls, position: Sequence[float], quaternion: Quaternion) -> "RigidTransform":
        return cls(rotation_matrix(quaternion), position)

    def inverse(self) -> "RigidTransform":
        inverse_rotation = self.rotation.T
        return RigidTransform(inverse_rotation, -inverse_rotation @ self.translation)

    def compose(self, other: "RigidTransform") -> "RigidTransform":
        return RigidTransform(
            self.rotation @ other.rotation,
            self.rotation @ other.translation + self.translation,
        )

    def apply_to_point(self, point: Sequence[float]) -> Vector3:
        result = self.rotation @ np.asarray(point, dtype=float) + self.translation
        return float(result[0]), float(result[1]), float(result[2])

    def rotate_vector(self, vector: Sequence[float]) -> Vector3:
        result = self.rotation @ np.asarray(vector, dtype=float)
        return float(result[0]), float(result[1]), float(result[2])


def frame_alignment(
    body_in_target_frame: RigidTransform, body_in_source_frame: RigidTransform
) -> RigidTransform:
    return body_in_target_frame.compose(body_in_source_frame.inverse())
