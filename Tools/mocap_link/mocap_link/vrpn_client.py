import select
import socket
import threading
import time
from dataclasses import replace

from .models import PoseSample, VrpnStatus
from .vrpn_protocol import (
    COOKIE_SIZE,
    SENDER_DESCRIPTION,
    TRACKER_POS_QUAT,
    TYPE_DESCRIPTION,
    UDP_DESCRIPTION,
    StreamDecoder,
    pack_message,
    pack_name,
    read_cookie,
    unpack_messages,
    unpack_name,
    unpack_tracker_pose,
    write_cookie,
)


class VrpnClient:
    def __init__(self, server, port, rigid_body, sensor=0, stale_timeout_s=0.1, reconnect_interval_s=2.0):
        self.server = server
        self.port = int(port)
        self.rigid_body = rigid_body
        self.sensor = int(sensor)
        self.stale_timeout_s = float(stale_timeout_s)
        self.reconnect_interval_s = float(reconnect_interval_s)
        self._status = VrpnStatus()
        self._latest_pose = None
        self._lock = threading.Lock()
        self._condition = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._thread = None
        self._tcp = None
        self._udp = None

    def start(self):
        if self._thread is not None:
            raise RuntimeError("VRPN client is already started")
        self._thread = threading.Thread(target=self._run, name="vrpn-client", daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        self._close_sockets()
        if self._thread is not None:
            self._thread.join(2)
            self._thread = None
        with self._condition:
            self._status = replace(self._status, connected=False)
            self._condition.notify_all()

    def status(self):
        with self._lock:
            return self._status

    def latest_pose(self, timeout_s=0):
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        with self._condition:
            while True:
                pose = self._latest_pose
                if pose is not None and time.monotonic_ns() - pose.arrival_monotonic_ns <= self.stale_timeout_s * 1e9:
                    return pose
                remaining = deadline - time.monotonic()
                if remaining <= 0 or self._stop.is_set():
                    return None
                self._condition.wait(min(remaining, 0.05))

    def _recv_exact(self, size):
        data = bytearray()
        while len(data) < size:
            chunk = self._tcp.recv(size - len(data))
            if not chunk:
                raise ConnectionError("VRPN server closed during handshake")
            data.extend(chunk)
        return bytes(data)

    def _close_sockets(self):
        with self._lock:
            sockets = (self._tcp, self._udp)
            self._tcp = None
            self._udp = None
            self._status = replace(self._status, connected=False)
        for sock in sockets:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

    def _connect(self):
        tcp = socket.create_connection((self.server, self.port), timeout=1.5)
        tcp.settimeout(1.5)
        tcp.sendall(write_cookie())
        with self._lock:
            self._tcp = tcp
        read_cookie(self._recv_exact(COOKIE_SIZE))
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.bind(("", 0))
        udp.setblocking(False)
        local_ip = tcp.getsockname()[0]
        udp_port = udp.getsockname()[1]
        with self._lock:
            self._udp = udp
        registration = b"".join([
            pack_message(UDP_DESCRIPTION, udp_port, local_ip.encode("ascii") + b"\0"),
            pack_message(SENDER_DESCRIPTION, 0, pack_name(self.rigid_body)),
            pack_message(TYPE_DESCRIPTION, 0, pack_name(TRACKER_POS_QUAT)),
        ])
        tcp.sendall(registration)
        tcp.setblocking(False)
        with self._condition:
            self._status = replace(self._status, connected=True, last_error="")
            self._condition.notify_all()
        return tcp, udp

    def _record_parse_error(self, error):
        with self._condition:
            self._status = replace(
                self._status,
                parse_errors=self._status.parse_errors + 1,
                last_error=str(error),
            )
            self._condition.notify_all()

    def _handle_message(self, message, sender_names, type_names):
        if message.type_id == SENDER_DESCRIPTION:
            sender_names[message.sender_id] = unpack_name(message.payload)
            return
        if message.type_id == TYPE_DESCRIPTION:
            type_names[message.sender_id] = unpack_name(message.payload)
            return
        if message.type_id < 0:
            return
        if type_names.get(message.type_id) != TRACKER_POS_QUAT or sender_names.get(message.sender_id) != self.rigid_body:
            return
        try:
            sensor, position, quaternion = unpack_tracker_pose(message.payload)
        except ValueError as exc:
            self._record_parse_error(exc)
            return
        if sensor != self.sensor:
            return
        now_ns = time.monotonic_ns()
        pose = PoseSample(
            sensor=sensor,
            source_time_us=message.source_time_us,
            position_flu=position,
            orientation_xyzw=quaternion,
            arrival_monotonic_ns=now_ns,
            received_wall_time_us=time.time_ns() // 1000,
        )
        with self._condition:
            self._latest_pose = pose
            self._status = replace(
                self._status,
                last_pose_monotonic_ns=now_ns,
                pose_count=self._status.pose_count + 1,
            )
            self._condition.notify_all()

    def _poll_connection(self, tcp, udp):
        decoder = StreamDecoder()
        sender_names = {}
        type_names = {}
        while not self._stop.is_set():
            readable, _, _ = select.select([tcp, udp], [], [], 0.1)
            if tcp in readable:
                data = tcp.recv(65535)
                if not data:
                    raise ConnectionError("VRPN server disconnected")
                for message in decoder.feed(data):
                    self._handle_message(message, sender_names, type_names)
            if udp in readable:
                datagram = udp.recv(65535)
                if datagram:
                    for message in unpack_messages(datagram):
                        self._handle_message(message, sender_names, type_names)

    def _run(self):
        while not self._stop.is_set():
            try:
                tcp, udp = self._connect()
                self._poll_connection(tcp, udp)
            except (OSError, ValueError, ConnectionError) as exc:
                if not self._stop.is_set():
                    with self._condition:
                        self._status = replace(
                            self._status,
                            connected=False,
                            reconnect_count=self._status.reconnect_count + 1,
                            last_error=str(exc),
                        )
                        self._latest_pose = None
                        self._condition.notify_all()
            finally:
                self._close_sockets()
            self._stop.wait(self.reconnect_interval_s)
