import struct
import time
from dataclasses import dataclass

MAGIC = b"vrpn: ver. 07.39"
COOKIE_SIZE = 24
ALIGN = 8
HEADER_SIZE = 24
MAX_PAYLOAD = 1024 * 1024
SENDER_DESCRIPTION = -1
TYPE_DESCRIPTION = -2
UDP_DESCRIPTION = -3
TRACKER_POS_QUAT = "vrpn_Tracker Pos_Quat"


@dataclass(frozen=True)
class Message:
    type_id: int
    sender_id: int
    seconds: int
    microseconds: int
    sequence: int
    payload: bytes

    @property
    def payload_len(self) -> int:
        return len(self.payload)

    @property
    def source_time_us(self) -> int:
        return self.seconds * 1_000_000 + self.microseconds


def _padding(length: int) -> int:
    return (-length) % ALIGN


def write_cookie() -> bytes:
    return MAGIC + b"  0" + bytes(COOKIE_SIZE - len(MAGIC) - 3)


def read_cookie(cookie: bytes) -> str:
    if len(cookie) != COOKIE_SIZE or not cookie.startswith(b"vrpn: ver. 07."):
        raise ValueError("unsupported VRPN cookie")
    try:
        version = cookie[:16].decode("ascii")
    except UnicodeDecodeError as exc:
        raise ValueError("invalid VRPN cookie encoding") from exc
    if len(version) != 16 or not version[-2:].isdigit():
        raise ValueError("invalid VRPN minor version")
    return version.split(" ", 1)[1].replace("ver. ", "")


def pack_name(name: str) -> bytes:
    encoded = name.encode("utf-8")
    if len(encoded) > 99:
        raise ValueError("VRPN name is too long")
    return struct.pack(">i", len(encoded)) + encoded


def unpack_name(payload: bytes) -> str:
    if len(payload) < 4:
        raise ValueError("missing VRPN name length")
    length = struct.unpack_from(">i", payload)[0]
    if length < 0 or length > 99 or 4 + length > len(payload):
        raise ValueError("invalid VRPN name length")
    return payload[4:4 + length].split(b"\0", 1)[0].decode("utf-8")


def pack_message(type_id: int, sender_id: int, payload: bytes = b"", now_us: int | None = None, sequence: int = 0) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("VRPN payload is too large")
    if now_us is None:
        now_us = time.time_ns() // 1000
    seconds, microseconds = divmod(int(now_us), 1_000_000)
    header = struct.pack(">IiiiiI", HEADER_SIZE + len(payload), seconds, microseconds, sender_id, type_id, sequence & 0xFFFFFFFF)
    return header + payload + bytes(_padding(len(payload)))


def unpack_messages(datagram: bytes) -> list[Message]:
    messages = []
    offset = 0
    while offset < len(datagram):
        if len(datagram) - offset < HEADER_SIZE:
            raise ValueError("truncated VRPN header")
        length, seconds, microseconds, sender_id, type_id, sequence = struct.unpack_from(">IiiiiI", datagram, offset)
        if length < HEADER_SIZE:
            raise ValueError("invalid VRPN message length")
        payload_len = length - HEADER_SIZE
        if payload_len > MAX_PAYLOAD:
            raise ValueError("VRPN payload is too large")
        total_len = HEADER_SIZE + payload_len + _padding(payload_len)
        if offset + total_len > len(datagram):
            raise ValueError("truncated VRPN payload")
        payload_start = offset + HEADER_SIZE
        payload = datagram[payload_start:payload_start + payload_len]
        messages.append(Message(type_id, sender_id, seconds, microseconds, sequence, payload))
        offset += total_len
    return messages


class StreamDecoder:
    def __init__(self):
        self._buffer = bytearray()

    def feed(self, data: bytes) -> list[Message]:
        self._buffer.extend(data)
        messages = []
        while len(self._buffer) >= 4:
            length = struct.unpack_from(">I", self._buffer)[0]
            if length < HEADER_SIZE or length - HEADER_SIZE > MAX_PAYLOAD:
                raise ValueError("invalid VRPN stream message length")
            payload_len = length - HEADER_SIZE
            total_len = HEADER_SIZE + payload_len + _padding(payload_len)
            if len(self._buffer) < total_len:
                break
            messages.extend(unpack_messages(bytes(self._buffer[:total_len])))
            del self._buffer[:total_len]
        return messages


def pack_tracker_pose(sensor: int, position, quaternion) -> bytes:
    if len(position) != 3 or len(quaternion) != 4:
        raise ValueError("tracker pose dimensions are invalid")
    return struct.pack(">ii7d", int(sensor), int(sensor), *(float(v) for v in position), *(float(v) for v in quaternion))


def unpack_tracker_pose(payload: bytes):
    if len(payload) != 64:
        raise ValueError(f"tracker pose payload must be 64 bytes, got {len(payload)}")
    sensor, _padding, *values = struct.unpack(">ii7d", payload)
    if sensor < 0:
        raise ValueError("tracker sensor index is negative")
    return sensor, tuple(values[:3]), tuple(values[3:7])
