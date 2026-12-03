import math
import time
from collections import deque
from dataclasses import dataclass, field

from .config import AppConfig
from .mavlink_link import MavlinkCodec, TelemetrySnapshot, TimesyncTracker
from .models import ConvertedPose, TimesyncStatus, VrpnStatus
from .transform import convert_pose, position_residual, wrap_angle_degrees, yaw_degrees_wxyz


@dataclass
class AppSnapshot:
    config: AppConfig | None = None
    vrpn: VrpnStatus = field(default_factory=VrpnStatus)
    telemetry: TelemetrySnapshot = field(default_factory=TelemetrySnapshot)
    timesync: TimesyncStatus = field(default_factory=TimesyncStatus)
    mocap_enabled: bool = False
    mocap_tx_state: str = "OFF"
    tx_count: int = 0
    tx_rate_hz: float = 0.0
    vrpn_rate_hz: float = 0.0
    invalid_pose_count: int = 0
    dropped_count: int = 0
    last_converted: ConvertedPose | None = None
    residual_position: tuple[float, float, float] | None = None
    residual_yaw_deg: float | None = None
    residual_reason: str = "Mocap unavailable"
    qgc_connected: bool = False
    qgc_peer: str | None = None
    link_stats: dict = field(default_factory=dict)
    attention: str = "Starting"
    last_error: str = ""
    now_monotonic_ns: int = 0


class MocapApplication:
    def __init__(self, config, vrpn, hub, codec=None, timesync=None, session_log=None):
        self.config = config
        self.vrpn = vrpn
        self.hub = hub
        self.codec = codec or MavlinkCodec(
            config.mocap.source_system,
            config.mocap.source_component,
            config.mocap.target_system,
            config.mocap.target_component,
        )
        self.timesync = timesync or TimesyncTracker(self.codec)
        self.session_log = session_log
        self.hub.on_upstream_message = self._on_message
        self.mocap_enabled = False
        self.tx_count = 0
        self.invalid_pose_count = 0
        self.dropped_count = 0
        self.last_error = ""
        self._started = False
        self._closed = False
        self._now_ns = time.monotonic_ns()
        self._wall_ns = time.time_ns()
        self._last_hb_ns = 0
        self._last_timesync_request_ns = 0
        self._last_telemetry_log_ns = 0
        self._last_input_arrival_ns = None
        self._next_tx_ns = 0
        self._last_tx_ns = 0
        self._last_converted = None
        self._input_times = deque()
        self._tx_times = deque()
        self._events = deque(maxlen=8)

    def start(self):
        if self._started:
            return
        self._started = True
        self._last_hb_ns = self._now_ns
        self._last_timesync_request_ns = self._now_ns
        self.hub.inject_mavlink(self.codec.encode_heartbeat())
        self.hub.inject_mavlink(self.timesync.request(self._wall_ns))
        if self.session_log:
            self.session_log.write("config", config=self.config, wall_time_ns=self._wall_ns, monotonic_ns=self._now_ns)

    def enable_mocap(self, monotonic_ns=None):
        now_ns = self._now_ns if monotonic_ns is None else monotonic_ns
        if self.mocap_enabled:
            return True
        if self.config.mocap.require_disarmed:
            telemetry = self.hub.telemetry()
            heartbeat_fresh = telemetry.armed is not None and now_ns - telemetry.heartbeat_last_ns <= 1_000_000_000
            if telemetry.armed is not False or not heartbeat_fresh:
                self.last_error = "Mocap start requires a fresh DISARMED PX4 heartbeat"
                return False
        self.mocap_enabled = True
        self.last_error = ""
        self._next_tx_ns = 0
        self._event("Mocap TX enabled")
        return True

    def disable_mocap(self):
        if self.mocap_enabled:
            self.mocap_enabled = False
            self._next_tx_ns = 0
            self._event("Mocap TX disabled")

    def toggle_mocap(self):
        if self.mocap_enabled:
            self.disable_mocap()
            return True
        return self.enable_mocap()

    def _event(self, text):
        self._events.append({"monotonic_ns": self._now_ns, "text": text})
        if self.session_log:
            self.session_log.write("event", text=text, wall_time_ns=self._wall_ns, monotonic_ns=self._now_ns)

    def _on_message(self, message):
        if message.get_type() == "TIMESYNC":
            reply, _ = self.timesync.handle(message, self._wall_ns, self._now_ns)
            if reply is not None:
                self.hub.inject_mavlink(reply)

    def _fresh_converted(self):
        pose = self.vrpn.latest_pose()
        if pose is None:
            return None
        if self._now_ns - pose.arrival_monotonic_ns > self.config.vrpn.stale_timeout_s * 1e9:
            return None
        if pose.arrival_monotonic_ns != self._last_input_arrival_ns:
            self._last_input_arrival_ns = pose.arrival_monotonic_ns
            self._input_times.append(self._now_ns)
            try:
                self._last_converted = convert_pose(
                    pose,
                    self.config.mocap.position_std_m,
                    self.config.mocap.orientation_std_rad,
                )
                self.last_error = ""
                if self.session_log:
                    self.session_log.write("vrpn", pose=pose, wall_time_ns=self._wall_ns, monotonic_ns=self._now_ns)
                if self.mocap_enabled and self._next_tx_ns and self._now_ns < self._next_tx_ns:
                    self.dropped_count += 1
            except ValueError as exc:
                self.invalid_pose_count += 1
                self.last_error = str(exc)
                return None
        return self._last_converted

    def tick(self, monotonic_ns=None, wall_ns=None):
        if self._closed:
            return
        self._now_ns = time.monotonic_ns() if monotonic_ns is None else monotonic_ns
        self._wall_ns = time.time_ns() if wall_ns is None else wall_ns
        self.hub.poll(0)
        if self._started:
            if self._now_ns - self._last_hb_ns >= 1_000_000_000:
                self._last_hb_ns = self._now_ns
                self.hub.inject_mavlink(self.codec.encode_heartbeat())
            if self._now_ns - self._last_timesync_request_ns >= 1_000_000_000:
                self._last_timesync_request_ns = self._now_ns
                self.hub.inject_mavlink(self.timesync.request(self._wall_ns))
        converted = self._fresh_converted()
        if self.mocap_enabled and converted is not None and self._now_ns >= self._next_tx_ns:
            time_us = self.timesync.remote_time_us(converted.received_wall_time_us * 1000)
            packet = self.codec.encode_odometry(converted, self.tx_count + 1, time_us)
            self.hub.inject_mavlink(packet)
            self.tx_count += 1
            self._last_tx_ns = self._now_ns
            self._tx_times.append(self._now_ns)
            period_ns = int(1e9 / self.config.mocap.rate_hz)
            self._next_tx_ns = self._now_ns + period_ns if self._next_tx_ns == 0 else max(self._next_tx_ns + period_ns, self._now_ns + period_ns)
            if self.session_log:
                self.session_log.write("tx", sequence=self.tx_count, pose=converted, wall_time_ns=self._wall_ns, monotonic_ns=self._now_ns)
        elif converted is None:
            self._next_tx_ns = 0
        if self.session_log and self._now_ns - self._last_telemetry_log_ns >= 1_000_000_000:
            self._last_telemetry_log_ns = self._now_ns
            self.session_log.write("telemetry", telemetry=self.hub.telemetry(), timesync=self.timesync.status, wall_time_ns=self._wall_ns, monotonic_ns=self._now_ns)

    def _rate(self, timestamps):
        cutoff = self._now_ns - 1_000_000_000
        while timestamps and timestamps[0] < cutoff:
            timestamps.popleft()
        return float(len(timestamps))

    def _residual(self):
        if not self.timesync.status.converged:
            return None, None, "TIMESYNC not converged"
        if self._last_converted is None or self._now_ns - self._last_converted.arrival_monotonic_ns > self.config.vrpn.stale_timeout_s * 1e9:
            return None, None, "Mocap stale or unavailable"
        telemetry = self.hub.telemetry()
        last_ekf_ns = telemetry.last_message_ns.get("ODOMETRY", 0)
        if telemetry.ekf_position is None or telemetry.ekf_orientation_wxyz is None or self._now_ns - last_ekf_ns > 250_000_000:
            return None, None, "Fresh EKF odometry unavailable"
        residual = position_residual(
            self._last_converted.position,
            telemetry.ekf_position,
            telemetry.ekf_orientation_wxyz,
            self.config.mocap.lever_arm_frd_m,
        )
        yaw_residual = wrap_angle_degrees(
            yaw_degrees_wxyz(self._last_converted.orientation_wxyz)
            - yaw_degrees_wxyz(telemetry.ekf_orientation_wxyz)
        )
        return residual, yaw_residual, ""

    def _attention(self):
        telemetry = self.hub.telemetry()
        heartbeat_stale = telemetry.armed is None or self._now_ns - telemetry.heartbeat_last_ns > 1_000_000_000
        if heartbeat_stale:
            return "FC HEARTBEAT STALE - check OneWLink and GPS2"
        if self._last_converted is None or self._now_ns - self._last_converted.arrival_monotonic_ns > self.config.vrpn.stale_timeout_s * 1e9:
            return "VRPN STALE - mocap TX paused"
        if telemetry.ev_active is False:
            return "EV NOT ACTIVE - check EKF2_EV_CTRL and PX4 fusion"
        if not self.timesync.status.converged:
            return "TIMESYNC NOT CONVERGED - residual unavailable"
        if not self.hub.qgc_connected:
            return "QGC OFFLINE - mocap unaffected"
        if not self.mocap_enabled:
            return "MOCAP TX OFF - press Enter to start"
        return "ALL MONITORED CHECKS PASS"

    def snapshot(self):
        residual, residual_yaw, residual_reason = self._residual()
        if self.mocap_enabled:
            tx_state = "ON" if self.tx_count and self._now_ns - self._last_tx_ns <= 2 * int(1e9 / self.config.mocap.rate_hz) else "STALE"
        else:
            tx_state = "OFF"
        return AppSnapshot(
            config=self.config,
            vrpn=self.vrpn.status(),
            telemetry=self.hub.telemetry(),
            timesync=self.timesync.status,
            mocap_enabled=self.mocap_enabled,
            mocap_tx_state=tx_state,
            tx_count=self.tx_count,
            tx_rate_hz=self._rate(self._tx_times),
            vrpn_rate_hz=self._rate(self._input_times),
            invalid_pose_count=self.invalid_pose_count,
            dropped_count=self.dropped_count,
            last_converted=self._last_converted,
            residual_position=residual,
            residual_yaw_deg=residual_yaw,
            residual_reason=residual_reason,
            qgc_connected=self.hub.qgc_connected,
            qgc_peer=str(self.hub.qgc_peer) if self.hub.qgc_peer else None,
            link_stats=dict(self.hub.stats),
            attention=self.last_error or self._attention(),
            last_error=self.last_error,
            now_monotonic_ns=self._now_ns,
        )

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.mocap_enabled = False
        self.vrpn.close()
        self.hub.close()
        if self.session_log:
            self.session_log.close()
