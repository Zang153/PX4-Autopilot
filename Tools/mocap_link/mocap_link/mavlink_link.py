import copy
import math
import struct
import time
from dataclasses import dataclass, field

from pymavlink.dialects.v20 import common

from .models import ConvertedPose, TimesyncStatus

ESTIMATOR_SENSOR_FUSION_STATUS_ID = 514
EV_INDEX = 2


class MAVLink_estimator_sensor_fusion_status_message(common.MAVLink_message):
    id = ESTIMATOR_SENSOR_FUSION_STATUS_ID
    msgname = "ESTIMATOR_SENSOR_FUSION_STATUS"
    fieldnames = ["intended", "active", "test_ratio"]
    ordered_fieldnames = ["test_ratio", "intended", "active"]
    fieldtypes = ["uint8_t", "uint8_t", "float"]
    fielddisplays_by_name = {}
    fieldenums_by_name = {}
    fieldunits_by_name = {}
    native_format = bytearray(b"<fBB")
    orders = [1, 2, 0]
    lengths = [9, 9, 9]
    array_lengths = [9, 9, 9]
    crc_extra = 197
    unpacker = struct.Struct("<9f9B9B")
    instance_field = None
    instance_offset = -1

    def __init__(self, intended, active, test_ratio):
        super().__init__(self.id, self.msgname)
        self._fieldnames = self.fieldnames
        self.intended = list(intended)
        self.active = list(active)
        self.test_ratio = list(test_ratio)

    def pack(self, mav, force_mavlink1=False):
        values = [*self.test_ratio, *self.intended, *self.active]
        return self._pack(mav, self.crc_extra, self.unpacker.pack(*values), force_mavlink1=force_mavlink1)


if ESTIMATOR_SENSOR_FUSION_STATUS_ID not in common.mavlink_map:
    common.mavlink_map[ESTIMATOR_SENSOR_FUSION_STATUS_ID] = MAVLink_estimator_sensor_fusion_status_message


@dataclass
class TelemetrySnapshot:
    armed: bool | None = None
    custom_mode: int = 0
    heartbeat_last_ns: int = 0
    radio_heartbeat_last_ns: int = 0
    position: tuple[float, float, float] | None = None
    velocity: tuple[float, float, float] | None = None
    rpy_deg: tuple[float, float, float] | None = None
    rates: tuple[float, float, float] | None = None
    ekf_position: tuple[float, float, float] | None = None
    ekf_orientation_wxyz: tuple[float, float, float, float] | None = None
    ekf_source_time_us: int = 0
    ev_intended: bool | None = None
    ev_active: bool | None = None
    ev_test_ratio: float = math.nan
    solution_status_flags: int = 0
    battery_remaining: float | None = None
    message_counts: dict[str, int] = field(default_factory=dict)
    last_message_ns: dict[str, int] = field(default_factory=dict)


class MavlinkCodec:
    def __init__(self, source_system=255, source_component=190, target_system=1, target_component=1):
        self.mav = common.MAVLink(None, srcSystem=source_system, srcComponent=0)
        self.odom_mav = common.MAVLink(None, srcSystem=source_system, srcComponent=source_component)
        self.source_system = source_system
        self.source_component = source_component
        self.target_system = target_system
        self.target_component = target_component
        self._telemetry = TelemetrySnapshot()
        self.parse_errors = 0

    def parse(self, data):
        try:
            result = self.mav.parse_buffer(data)
        except Exception:
            self.parse_errors += 1
            return []
        if result is None:
            return []
        messages = result if isinstance(result, list) else [result]
        now_ns = time.monotonic_ns()
        for message in messages:
            self._apply(message, now_ns)
        return messages

    def _apply(self, message, now_ns):
        message_type = message.get_type()
        self._telemetry.message_counts[message_type] = self._telemetry.message_counts.get(message_type, 0) + 1
        self._telemetry.last_message_ns[message_type] = now_ns
        if message_type == "HEARTBEAT" and message.get_srcSystem() == self.target_system:
            if message.autopilot == common.MAV_AUTOPILOT_PX4:
                self._telemetry.armed = bool(message.base_mode & common.MAV_MODE_FLAG_SAFETY_ARMED)
                self._telemetry.custom_mode = message.custom_mode
                self._telemetry.heartbeat_last_ns = now_ns
            elif message.get_srcComponent() == 68:
                self._telemetry.radio_heartbeat_last_ns = now_ns
        elif message_type == "LOCAL_POSITION_NED":
            self._telemetry.position = (message.x, message.y, message.z)
            self._telemetry.velocity = (message.vx, message.vy, message.vz)
        elif message_type == "ATTITUDE":
            self._telemetry.rpy_deg = tuple(math.degrees(value) for value in (message.roll, message.pitch, message.yaw))
            self._telemetry.rates = (message.rollspeed, message.pitchspeed, message.yawspeed)
        elif message_type == "ODOMETRY":
            self._telemetry.ekf_position = (message.x, message.y, message.z)
            self._telemetry.ekf_orientation_wxyz = tuple(message.q)
            self._telemetry.ekf_source_time_us = message.time_usec
            self._telemetry.position = (message.x, message.y, message.z)
            self._telemetry.velocity = (message.vx, message.vy, message.vz)
            self._telemetry.rates = (message.rollspeed, message.pitchspeed, message.yawspeed)
        elif message_type == "ESTIMATOR_STATUS":
            self._telemetry.solution_status_flags = message.flags
        elif message_type == "ESTIMATOR_SENSOR_FUSION_STATUS":
            self._telemetry.ev_intended = bool(message.intended[EV_INDEX] & 1)
            self._telemetry.ev_active = bool(message.active[EV_INDEX] & 1)
            self._telemetry.ev_test_ratio = message.test_ratio[EV_INDEX]
        elif message_type == "BATTERY_STATUS" and message.battery_remaining >= 0:
            self._telemetry.battery_remaining = float(message.battery_remaining)

    def telemetry(self):
        return copy.deepcopy(self._telemetry)

    def _pack(self, message, odometry=False):
        mav = self.odom_mav if odometry else self.mav
        packet = message.pack(mav)
        mav.seq = (mav.seq + 1) & 0xFF
        return packet

    def encode_odometry(self, pose: ConvertedPose, sample_sequence=0, time_us=None):
        if time_us is None:
            time_us = time.time_ns() // 1000
        pose_covariance = [0.0] * 21
        pose_covariance[0], pose_covariance[6], pose_covariance[11] = pose.position_variance
        pose_covariance[15], pose_covariance[18], pose_covariance[20] = pose.orientation_variance
        message = common.MAVLink_odometry_message(
            time_usec=int(time_us),
            frame_id=common.MAV_FRAME_LOCAL_NED,
            child_frame_id=common.MAV_FRAME_BODY_FRD,
            x=pose.position[0],
            y=pose.position[1],
            z=pose.position[2],
            q=pose.orientation_wxyz,
            vx=pose.velocity[0],
            vy=pose.velocity[1],
            vz=pose.velocity[2],
            rollspeed=pose.angular_velocity[0],
            pitchspeed=pose.angular_velocity[1],
            yawspeed=pose.angular_velocity[2],
            pose_covariance=pose_covariance,
            velocity_covariance=[math.nan] * 21,
            reset_counter=0,
            estimator_type=common.MAV_ESTIMATOR_TYPE_VISION,
            quality=100,
        )
        return self._pack(message, odometry=True)

    def encode_timesync(self, tc1, ts1):
        return self._pack(common.MAVLink_timesync_message(tc1=int(tc1), ts1=int(ts1)))

    def encode_heartbeat(self):
        message = common.MAVLink_heartbeat_message(
            type=common.MAV_TYPE_GENERIC,
            autopilot=common.MAV_AUTOPILOT_INVALID,
            base_mode=0,
            custom_mode=0,
            system_status=common.MAV_STATE_ACTIVE,
            mavlink_version=3,
        )
        return self._pack(message)


class TimesyncTracker:
    def __init__(self, codec: MavlinkCodec, required_samples=3):
        self.codec = codec
        self.required_samples = int(required_samples)
        self._pending = {}
        self._status = TimesyncStatus()

    @property
    def status(self):
        return self._status

    def request(self, local_wall_ns=None):
        if local_wall_ns is None:
            local_wall_ns = time.time_ns()
        ts1 = local_wall_ns // 1000
        self._pending[ts1] = local_wall_ns
        if len(self._pending) > 32:
            self._pending.pop(next(iter(self._pending)))
        return self.codec.encode_timesync(tc1=0, ts1=ts1)

    def handle(self, message, arrival_wall_ns=None, monotonic_ns=None):
        if arrival_wall_ns is None:
            arrival_wall_ns = time.time_ns()
        if monotonic_ns is None:
            monotonic_ns = time.monotonic_ns()
        if message.tc1 == 0:
            return self.codec.encode_timesync(tc1=arrival_wall_ns // 1000, ts1=message.ts1), self._status
        sent_ns = self._pending.pop(message.ts1, None)
        if sent_ns is None:
            return None, self._status
        rtt_ns = arrival_wall_ns - sent_ns
        if rtt_ns < 0 or rtt_ns > 10_000_000_000:
            return None, self._status
        offset_ns = message.tc1 * 1000 + rtt_ns // 2 - arrival_wall_ns
        self._status = TimesyncStatus(
            converged=self._status.sample_count + 1 >= self.required_samples,
            offset_ns=offset_ns,
            rtt_ns=rtt_ns,
            sample_count=self._status.sample_count + 1,
            last_update_monotonic_ns=monotonic_ns,
        )
        return None, self._status

    def remote_time_us(self, local_wall_ns=None):
        if local_wall_ns is None:
            local_wall_ns = time.time_ns()
        offset = self._status.offset_ns if self._status.converged else 0
        return (local_wall_ns + offset) // 1000
