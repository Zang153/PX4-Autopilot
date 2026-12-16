from dataclasses import dataclass
from typing import Tuple

Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


@dataclass(frozen=True)
class PoseSample:
    sensor: int
    source_time_us: int
    position_flu: Vector3
    orientation_xyzw: Quaternion
    arrival_monotonic_ns: int
    received_wall_time_us: int


@dataclass(frozen=True)
class ConvertedPose:
    source_time_us: int
    arrival_monotonic_ns: int
    received_wall_time_us: int
    position: Vector3
    orientation_wxyz: Quaternion
    velocity: Vector3
    angular_velocity: Vector3
    position_variance: Vector3
    orientation_variance: Vector3


@dataclass(frozen=True)
class VrpnStatus:
    connected: bool = False
    last_pose_monotonic_ns: int = 0
    pose_count: int = 0
    parse_errors: int = 0
    reconnect_count: int = 0
    last_error: str = ""


@dataclass(frozen=True)
class TimesyncStatus:
    converged: bool = False
    offset_ns: int = 0
    rtt_ns: int = 0
    sample_count: int = 0
    last_update_monotonic_ns: int = 0
