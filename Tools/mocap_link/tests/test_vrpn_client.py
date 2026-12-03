import time

from mocap_link.vrpn_client import VrpnClient
from mocap_link.vrpn_protocol import pack_message
from vrpn_server import SimulatedVrpnServer


def make_client(server, **kwargs):
    return VrpnClient(
        "127.0.0.1",
        server.port,
        "sunray_zyx",
        stale_timeout_s=kwargs.pop("stale_timeout_s", 0.15),
        reconnect_interval_s=kwargs.pop("reconnect_interval_s", 0.05),
        **kwargs,
    )


def test_native_client_receives_tcp_pose():
    with SimulatedVrpnServer(udp=False, fragment=True) as server:
        client = make_client(server)
        client.start()
        try:
            server.emit_pose((1, 2, 3), (0, 0, 0, 1), use_udp=False)
            pose = client.latest_pose(timeout_s=1)
            assert pose is not None
            assert pose.position_flu == (1.0, 2.0, 3.0)
            assert pose.orientation_xyzw == (0.0, 0.0, 0.0, 1.0)
            assert pose.source_time_us > 0
        finally:
            client.close()


def test_native_client_receives_low_latency_udp_pose():
    with SimulatedVrpnServer(udp=True) as server:
        client = make_client(server)
        client.start()
        try:
            server.emit_pose((4, 5, 6), (0, 0, 0, 1), use_udp=True)
            pose = client.latest_pose(timeout_s=1)
            assert pose is not None
            assert pose.position_flu == (4.0, 5.0, 6.0)
        finally:
            client.close()


def test_invalid_pose_is_counted_and_not_emitted():
    with SimulatedVrpnServer(udp=False) as server:
        client = make_client(server)
        client.start()
        try:
            assert server.connected.wait(1)
            server.emit_raw(pack_message(0, 0, b"bad"))
            deadline = time.monotonic() + 1
            while client.status().parse_errors == 0 and time.monotonic() < deadline:
                time.sleep(0.01)
            assert client.status().parse_errors == 1
            assert client.latest_pose() is None
        finally:
            client.close()


def test_pose_becomes_stale():
    with SimulatedVrpnServer(udp=False) as server:
        client = make_client(server, stale_timeout_s=0.05)
        client.start()
        try:
            server.emit_pose((1, 2, 3), (0, 0, 0, 1), use_udp=False)
            assert client.latest_pose(timeout_s=1) is not None
            time.sleep(0.08)
            assert client.latest_pose() is None
        finally:
            client.close()


def test_client_reconnects_after_server_disconnect():
    with SimulatedVrpnServer(udp=False) as server:
        client = make_client(server)
        client.start()
        try:
            server.emit_pose((1, 2, 3), (0, 0, 0, 1), use_udp=False)
            assert client.latest_pose(timeout_s=1) is not None
            initial_count = client.status().pose_count
            server.drop_client()
            deadline = time.monotonic() + 2
            while client.status().reconnect_count == 0 and time.monotonic() < deadline:
                time.sleep(0.01)
            assert server.connected.wait(1)
            server.emit_pose((7, 8, 9), (0, 0, 0, 1), use_udp=False)
            deadline = time.monotonic() + 1
            while client.status().pose_count == initial_count and time.monotonic() < deadline:
                time.sleep(0.01)
            assert client.status().pose_count > initial_count
            assert client.latest_pose().position_flu == (7.0, 8.0, 9.0)
        finally:
            client.close()
