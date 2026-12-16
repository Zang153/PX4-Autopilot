import socket
import time

from mocap_link.link_hub import LinkHub
from mocap_link.mavlink_link import MavlinkCodec
from pymavlink.dialects.v20 import common


class UdpPeer:
    def __init__(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("127.0.0.1", 0))
        self.socket.setblocking(False)
        self.address = self.socket.getsockname()
        self.mav = common.MAVLink(None, srcSystem=1, srcComponent=1)

    def heartbeat_packet(self):
        message = common.MAVLink_heartbeat_message(
            type=common.MAV_TYPE_QUADROTOR,
            autopilot=common.MAV_AUTOPILOT_PX4,
            base_mode=0,
            custom_mode=0,
            system_status=common.MAV_STATE_STANDBY,
            mavlink_version=3,
        )
        return message.pack(self.mav)

    def send(self, packet, address):
        self.socket.sendto(packet, address)

    def receive(self):
        try:
            return self.socket.recvfrom(65535)[0]
        except BlockingIOError:
            return None

    def close(self):
        self.socket.close()


def wait_for_packet(peer, timeout=1):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        packet = peer.receive()
        if packet is not None:
            return packet
        time.sleep(0.005)
    return None


def test_hub_forwards_both_directions_and_injects_tool_packets():
    px4 = UdpPeer()
    qgc = UdpPeer()
    hub = LinkHub("127.0.0.1", px4.address[1], "127.0.0.1", 0, qgc_timeout_s=0.1)
    try:
        qgc.send(qgc.heartbeat_packet(), hub.qgc_address)
        hub.poll(0.01)
        assert wait_for_packet(px4) is not None
        assert hub.qgc_connected is True

        px4.send(px4.heartbeat_packet(), ("127.0.0.1", hub.upstream_address[1]))
        hub.poll(0.01)
        assert wait_for_packet(qgc) is not None

        tool_packet = qgc.heartbeat_packet()
        hub.inject_mavlink(tool_packet)
        assert wait_for_packet(px4) == tool_packet

        time.sleep(0.12)
        assert hub.qgc_connected is False
        hub.inject_mavlink(tool_packet)
        assert wait_for_packet(px4) == tool_packet
    finally:
        hub.close()
        px4.close()
        qgc.close()


def test_bootstrap_qgc_receives_telemetry_before_first_qgc_packet():
    px4 = UdpPeer()
    qgc = UdpPeer()
    hub = LinkHub(
        "127.0.0.1",
        px4.address[1],
        "127.0.0.1",
        0,
        qgc_bootstrap=("127.0.0.1", qgc.address[1]),
    )
    try:
        assert hub.qgc_connected is False
        px4.send(px4.heartbeat_packet(), ("127.0.0.1", hub.upstream_address[1]))
        hub.poll(0.01)
        assert wait_for_packet(qgc) is not None
        assert hub.qgc_connected is False
    finally:
        hub.close()
        px4.close()
        qgc.close()


def test_hub_does_not_learn_qgc_from_invalid_datagram():
    px4 = UdpPeer()
    qgc = UdpPeer()
    hub = LinkHub("127.0.0.1", px4.address[1], "127.0.0.1", 0)
    try:
        qgc.send(b"not mavlink", hub.qgc_address)
        hub.poll(0.01)
        assert hub.qgc_connected is False
        assert wait_for_packet(px4, 0.05) is None
    finally:
        hub.close()
        px4.close()
        qgc.close()
