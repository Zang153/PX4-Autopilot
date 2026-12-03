import math
import socket
import threading
import time

from mocap_link.mavlink_link import ESTIMATOR_SENSOR_FUSION_STATUS_ID, EV_INDEX, MavlinkCodec
from pymavlink.dialects.v20 import common


class SimulatedPx4:
    def __init__(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1", 0))
        self.socket.settimeout(0.02)
        self.port = self.socket.getsockname()[1]
        self.codec = MavlinkCodec(target_system=255)
        self.remote = common.MAVLink(None, srcSystem=1, srcComponent=1)
        self.peer = None
        self.odometry = []
        self.last_odometry = None
        self.last_odometry_monotonic = 0.0
        self.error = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def _send(self, message):
        if self.peer is not None:
            self.socket.sendto(message.pack(self.remote), self.peer)
            self.remote.seq = (self.remote.seq + 1) & 0xFF

    def _heartbeat(self):
        return common.MAVLink_heartbeat_message(
            type=common.MAV_TYPE_QUADROTOR,
            autopilot=common.MAV_AUTOPILOT_PX4,
            base_mode=0,
            custom_mode=0,
            system_status=common.MAV_STATE_STANDBY,
            mavlink_version=3,
        )

    def _fusion_status(self):
        intended = [0] * 9
        active = [0] * 9
        intended[EV_INDEX] = 1
        active[EV_INDEX] = 1
        return common.mavlink_map[ESTIMATOR_SENSOR_FUSION_STATUS_ID](intended, active, [math.nan] * 9)

    def _run(self):
        next_heartbeat = 0.0
        next_fusion = 0.0
        try:
            while not self._stop.is_set():
                try:
                    data, address = self.socket.recvfrom(65535)
                    self.peer = address
                    for message in self.codec.parse(data):
                        if message.get_type() == "ODOMETRY":
                            self.odometry.append(message)
                            self.last_odometry = message
                            self.last_odometry_monotonic = time.monotonic()
                        elif message.get_type() == "TIMESYNC" and message.tc1 == 0:
                            self._send(common.MAVLink_timesync_message(tc1=time.time_ns() // 1000, ts1=message.ts1))
                except socket.timeout:
                    pass
                now = time.monotonic()
                if self.peer is not None and now >= next_heartbeat:
                    next_heartbeat = now + 0.1
                    self._send(self._heartbeat())
                if self.peer is not None and now >= next_fusion:
                    next_fusion = now + 0.2
                    self._send(self._fusion_status())
        except Exception as exc:
            self.error = exc

    def close(self):
        self._stop.set()
        self._thread.join(2)
        self.socket.close()
        if self.error:
            raise self.error


class SimulatedQgc:
    def __init__(self, hub_address):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1", 0))
        self.socket.settimeout(0.02)
        self.hub_address = hub_address
        self.remote = common.MAVLink(None, srcSystem=254, srcComponent=0)
        self.codec = MavlinkCodec()
        self.heartbeat_count = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def _run(self):
        next_heartbeat = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= next_heartbeat:
                next_heartbeat = now + 0.1
                message = common.MAVLink_heartbeat_message(
                    type=common.MAV_TYPE_GENERIC,
                    autopilot=common.MAV_AUTOPILOT_INVALID,
                    base_mode=0,
                    custom_mode=0,
                    system_status=common.MAV_STATE_ACTIVE,
                    mavlink_version=3,
                )
                self.socket.sendto(message.pack(self.remote), self.hub_address)
                self.remote.seq = (self.remote.seq + 1) & 0xFF
            try:
                data, _ = self.socket.recvfrom(65535)
                self.heartbeat_count += len(self.codec.parse(data))
            except socket.timeout:
                pass

    def close(self):
        self._stop.set()
        self._thread.join(2)
        self.socket.close()
