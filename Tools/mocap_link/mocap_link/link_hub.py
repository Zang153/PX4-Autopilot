import select
import socket
import time

from pymavlink.dialects.v20 import common

from .mavlink_link import MavlinkCodec


class LinkHub:
    def __init__(self, upstream_ip, upstream_port, qgc_listen_ip, qgc_listen_port, qgc_timeout_s=5.0, on_upstream_message=None, qgc_bootstrap=None):
        self.upstream = (upstream_ip, int(upstream_port))
        self.qgc_timeout_s = float(qgc_timeout_s)
        self.on_upstream_message = on_upstream_message
        self.upstream_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.upstream_socket.bind(("", 0))
        self.upstream_socket.setblocking(False)
        self.qgc_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.qgc_socket.bind((qgc_listen_ip, int(qgc_listen_port)))
        self.qgc_socket.setblocking(False)
        self.upstream_codec = MavlinkCodec()
        self.qgc_mav = common.MAVLink(None, srcSystem=255, srcComponent=0)
        self._qgc_bootstrap = qgc_bootstrap
        self._qgc_peer = qgc_bootstrap
        self._qgc_last_seen = 0.0
        self._closed = False
        self.stats = {
            "upstream_rx_bytes": 0,
            "upstream_tx_bytes": 0,
            "qgc_rx_bytes": 0,
            "qgc_tx_bytes": 0,
            "upstream_messages": 0,
            "qgc_messages": 0,
            "injected_messages": 0,
            "parse_errors": 0,
        }

    @property
    def upstream_address(self):
        return self.upstream_socket.getsockname()

    @property
    def qgc_address(self):
        return self.qgc_socket.getsockname()

    @property
    def qgc_peer(self):
        return self._qgc_peer if self.qgc_connected else None

    @property
    def qgc_connected(self):
        return self._qgc_peer is not None and self._qgc_last_seen > 0 and time.monotonic() - self._qgc_last_seen <= self.qgc_timeout_s

    def telemetry(self):
        return self.upstream_codec.telemetry()

    def inject_mavlink(self, packet):
        if self._closed:
            raise RuntimeError("link hub is closed")
        sent = self.upstream_socket.sendto(packet, self.upstream)
        self.stats["upstream_tx_bytes"] += sent
        self.stats["injected_messages"] += 1

    def _valid_qgc_datagram(self, data):
        try:
            result = self.qgc_mav.parse_char(data)
        except Exception:
            return False
        if result is None:
            return False
        messages = result if isinstance(result, list) else [result]
        self.stats["qgc_messages"] += len(messages)
        return bool(messages)

    def _read_upstream(self):
        data, _ = self.upstream_socket.recvfrom(65535)
        self.stats["upstream_rx_bytes"] += len(data)
        messages = self.upstream_codec.parse(data)
        self.stats["upstream_messages"] += len(messages)
        if self.on_upstream_message is not None:
            for message in messages:
                self.on_upstream_message(message)
        if self._qgc_peer is not None:
            sent = self.qgc_socket.sendto(data, self._qgc_peer)
            self.stats["qgc_tx_bytes"] += sent

    def _read_qgc(self):
        data, address = self.qgc_socket.recvfrom(65535)
        self.stats["qgc_rx_bytes"] += len(data)
        if not self._valid_qgc_datagram(data):
            self.stats["parse_errors"] += 1
            return
        self._qgc_peer = address
        self._qgc_last_seen = time.monotonic()
        sent = self.upstream_socket.sendto(data, self.upstream)
        self.stats["upstream_tx_bytes"] += sent

    def poll(self, timeout=0):
        if self._closed:
            return
        readable, _, _ = select.select([self.upstream_socket, self.qgc_socket], [], [], timeout)
        for sock in readable:
            for _ in range(64):
                try:
                    if sock is self.upstream_socket:
                        self._read_upstream()
                    else:
                        self._read_qgc()
                except BlockingIOError:
                    break

    def close(self):
        if self._closed:
            return
        self._closed = True
        self.upstream_socket.close()
        self.qgc_socket.close()
