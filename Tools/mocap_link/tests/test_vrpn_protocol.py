import time

import pytest

from mocap_link.vrpn_protocol import (
    COOKIE_SIZE,
    Message,
    pack_message,
    pack_name,
    pack_tracker_pose,
    read_cookie,
    unpack_messages,
    unpack_tracker_pose,
    write_cookie,
)


def test_cookie_has_vrpn_major_version_and_fixed_size():
    cookie = write_cookie()
    assert len(cookie) == COOKIE_SIZE == 24
    assert read_cookie(cookie) == "07.39"
    with pytest.raises(ValueError):
        read_cookie(b"not a vrpn cookie".ljust(COOKIE_SIZE, b"\0"))


def test_sender_type_and_pose_messages_round_trip_with_padding():
    type_message = pack_message(-2, 0, pack_name("vrpn_Tracker Pos_Quat"), now_us=1_000_001)
    pose_message = pack_message(0, 0, pack_tracker_pose(0, (1, 2, 3), (0, 0, 0, 1)), now_us=1_000_002)
    datagram = type_message + pose_message
    messages = unpack_messages(datagram)
    assert [message.type_id for message in messages] == [-2, 0]
    assert messages[1].payload_len == 64
    sensor, position, quaternion = unpack_tracker_pose(messages[1].payload)
    assert sensor == 0
    assert position == (1.0, 2.0, 3.0)
    assert quaternion == (0.0, 0.0, 0.0, 1.0)


def test_stream_decoder_handles_fragmentation_and_multiple_messages():
    from mocap_link.vrpn_protocol import StreamDecoder

    packet = pack_message(0, 0, pack_tracker_pose(2, (4, 5, 6), (0, 0, 0, 1)))
    decoder = StreamDecoder()
    assert decoder.feed(packet[:3]) == []
    assert decoder.feed(packet[3:19]) == []
    messages = decoder.feed(packet[19:] + packet)
    assert len(messages) == 2
    assert all(message.payload_len == 64 for message in messages)


def test_udp_decoder_rejects_truncated_datagram():
    packet = pack_message(0, 0, pack_tracker_pose(0, (1, 2, 3), (0, 0, 0, 1)))
    with pytest.raises(ValueError):
        unpack_messages(packet[:-1])


def test_name_decoder_accepts_real_server_nul_terminated_names():
    import struct
    from mocap_link.vrpn_protocol import unpack_name

    name = "AM2"
    payload = struct.pack(">i", len(name) + 1) + name.encode("ascii") + b"\0"
    assert unpack_name(payload) == "AM2"


def test_udp_description_contains_callback_address():
    message = pack_message(-3, 3883, b"192.168.20.20\0")
    parsed = unpack_messages(message)[0]
    assert parsed.sender_id == 3883
    assert parsed.payload.rstrip(b"\0") == b"192.168.20.20"
