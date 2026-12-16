import socket
import threading
import time

from mocap_link.vrpn_protocol import (
    SENDER_DESCRIPTION,
    TRACKER_POS_QUAT,
    TYPE_DESCRIPTION,
    UDP_DESCRIPTION,
    StreamDecoder,
    pack_message,
    pack_name,
    pack_tracker_pose,
    read_cookie,
    write_cookie,
)


class SimulatedVrpnServer:
    def __init__(self, rigid_body="sunray_zyx", udp=True, fragment=False):
        self.rigid_body = rigid_body
        self.udp = udp
        self.fragment = fragment
        self._listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind(("127.0.0.1", 0))
        self._listener.listen(2)
        self._listener.settimeout(0.1)
        self.port = self._listener.getsockname()[1]
        self._udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._connection = None
        self._udp_target = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.connected = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *args):
        self.close()

    def _recv_exact(self, connection, size):
        data = bytearray()
        while len(data) < size:
            chunk = connection.recv(size - len(data))
            if not chunk:
                raise ConnectionError("client closed")
            data.extend(chunk)
        return bytes(data)

    def _send_tcp(self, data):
        with self._lock:
            if self._connection is None:
                raise ConnectionError("no client")
            if self.fragment:
                for byte in data:
                    self._connection.sendall(bytes([byte]))
            else:
                self._connection.sendall(data)

    def _advertise(self):
        self._send_tcp(pack_message(SENDER_DESCRIPTION, 0, pack_name(self.rigid_body)))
        self._send_tcp(pack_message(TYPE_DESCRIPTION, 0, pack_name(TRACKER_POS_QUAT)))
        self.connected.set()

    def _handle_client(self, connection):
        with self._lock:
            self._connection = connection
            self._udp_target = None
        self.connected.clear()
        connection.settimeout(2)
        connection.sendall(write_cookie())
        read_cookie(self._recv_exact(connection, 24))
        connection.settimeout(0.1)
        connection.setblocking(False)
        decoder = StreamDecoder()
        self._advertise()
        while not self._stop.is_set():
            try:
                data = connection.recv(65535)
                if not data:
                    break
                for message in decoder.feed(data):
                    if message.type_id == UDP_DESCRIPTION:
                        address = message.payload.rstrip(b"\0").decode("ascii")
                        self._udp_target = (address, message.sender_id)
            except BlockingIOError:
                time.sleep(0.005)
            except (ConnectionError, OSError):
                break
        with self._lock:
            if self._connection is connection:
                self._connection = None
        self.connected.clear()
        try:
            connection.close()
        except OSError:
            pass

    def _run(self):
        while not self._stop.is_set():
            try:
                connection, _ = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self._handle_client(connection)

    def emit_pose(self, position, quaternion, use_udp=None):
        if not self.connected.wait(1):
            raise TimeoutError("client did not connect")
        packet = pack_message(0, 0, pack_tracker_pose(0, position, quaternion))
        if use_udp is None:
            use_udp = self.udp
        if use_udp:
            deadline = time.monotonic() + 1
            while self._udp_target is None and time.monotonic() < deadline:
                time.sleep(0.005)
            if self._udp_target is None:
                raise TimeoutError("client UDP endpoint was not learned")
            self._udp_socket.sendto(packet, self._udp_target)
        else:
            self._send_tcp(packet)

    def emit_raw(self, packet, use_udp=False):
        if use_udp:
            if self._udp_target is None:
                raise ConnectionError("no UDP target")
            self._udp_socket.sendto(packet, self._udp_target)
        else:
            self._send_tcp(packet)

    def drop_client(self):
        with self._lock:
            connection = self._connection
            self._connection = None
        if connection is not None:
            connection.close()
        self.connected.clear()

    def close(self):
        self._stop.set()
        self.drop_client()
        try:
            self._listener.close()
        except OSError:
            pass
        self._udp_socket.close()
        if self._thread.is_alive():
            self._thread.join(2)
