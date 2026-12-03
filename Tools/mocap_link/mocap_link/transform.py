import math

import numpy as np

from .models import ConvertedPose, PoseSample

_FLU_TO_NED = np.diag([1.0, -1.0, -1.0])


def _xyzw_to_matrix(quaternion) -> np.ndarray:
    q = np.asarray(quaternion, dtype=np.float64)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError("quaternion must be finite shape (4,)")
    norm = float(np.linalg.norm(q))
    if norm < 1e-8:
        raise ValueError("quaternion norm is zero")
    x, y, z, w = q / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _wxyz_to_matrix(quaternion) -> np.ndarray:
    w, x, y, z = quaternion
    return _xyzw_to_matrix((x, y, z, w))


def _matrix_to_wxyz(matrix: np.ndarray) -> np.ndarray:
    m = np.asarray(matrix, dtype=np.float64)
    trace = float(np.trace(m))
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q = np.array([0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s])
    else:
        i = int(np.argmax(np.diag(m)))
        if i == 0:
            s = math.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
            q = np.array([(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s])
        elif i == 1:
            s = math.sqrt(1 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
            q = np.array([(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s])
        else:
            s = math.sqrt(1 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
            q = np.array([(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s])
    q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q


def convert_pose(sample: PoseSample, position_std_m: float = 0.02, orientation_std_rad: float = 0.05) -> ConvertedPose:
    position = np.asarray(sample.position_flu, dtype=np.float64)
    if position.shape != (3,) or not np.all(np.isfinite(position)):
        raise ValueError("position must be finite shape (3,)")
    converted_position = _FLU_TO_NED @ position
    orientation = _matrix_to_wxyz(_FLU_TO_NED @ _xyzw_to_matrix(sample.orientation_xyzw) @ _FLU_TO_NED)
    unknown = (math.nan, math.nan, math.nan)
    return ConvertedPose(
        source_time_us=sample.source_time_us,
        arrival_monotonic_ns=sample.arrival_monotonic_ns,
        received_wall_time_us=sample.received_wall_time_us,
        position=tuple(float(value) for value in converted_position),
        orientation_wxyz=tuple(float(value) for value in orientation),
        velocity=unknown,
        angular_velocity=unknown,
        position_variance=(float(position_std_m) ** 2,) * 3,
        orientation_variance=(float(orientation_std_rad) ** 2,) * 3,
    )


def position_residual(mocap_position, ekf_position, ekf_orientation_wxyz, lever_arm_frd_m):
    mocap = np.asarray(mocap_position, dtype=np.float64)
    vehicle = np.asarray(ekf_position, dtype=np.float64)
    lever_arm = np.asarray(lever_arm_frd_m, dtype=np.float64)
    if mocap.shape != (3,) or vehicle.shape != (3,) or lever_arm.shape != (3,):
        raise ValueError("position and lever arm must have shape (3,)")
    if not all(np.all(np.isfinite(value)) for value in (mocap, vehicle, lever_arm)):
        raise ValueError("residual inputs must be finite")
    predicted_sensor = vehicle + _wxyz_to_matrix(ekf_orientation_wxyz) @ lever_arm
    return tuple(float(value) for value in mocap - predicted_sensor)


def yaw_degrees_wxyz(quaternion) -> float:
    matrix = _wxyz_to_matrix(quaternion)
    return math.degrees(math.atan2(matrix[1, 0], matrix[0, 0]))


def wrap_angle_degrees(angle: float) -> float:
    return (float(angle) + 180.0) % 360.0 - 180.0
