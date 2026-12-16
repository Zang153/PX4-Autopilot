import math
import time

from mocap_link.application import MocapApplication
from mocap_link.config import load_config
from mocap_link.mavlink_link import MavlinkCodec, TimesyncTracker
from mocap_link.models import PoseSample, TimesyncStatus, VrpnStatus
from pathlib import Path


EXAMPLE = Path(__file__).resolve().parents[1] / "config.example.yaml"


class FakeVrpn:
    def __init__(self):
        self.pose = None
        self.closed = False

    def latest_pose(self, timeout_s=0):
        return self.pose

    def status(self):
        return VrpnStatus(connected=True, last_pose_monotonic_ns=self.pose.arrival_monotonic_ns if self.pose else 0)

    def close(self):
        self.closed = True


class FakeHub:
    def __init__(self, codec):
        self.codec = codec
        self.packets = []
        self.qgc_connected = False
        self.qgc_peer = None
        self.stats = {}
        self.on_upstream_message = None
        self.closed = False

    def telemetry(self):
        return self.codec.telemetry()

    def inject_mavlink(self, packet):
        self.packets.append(packet)

    def poll(self, timeout=0):
        pass

    def close(self):
        self.closed = True


def make_app():
    codec = MavlinkCodec()
    hub = FakeHub(codec)
    vrpn = FakeVrpn()
    app = MocapApplication(load_config(EXAMPLE), vrpn, hub, codec=codec, timesync=TimesyncTracker(codec), session_log=None)
    return app, vrpn, hub, codec


def set_pose(vrpn, arrival_ns, wall_us=1_700_000_000_000_000, position=(1, 2, 3)):
    vrpn.pose = PoseSample(
        sensor=0,
        source_time_us=123,
        position_flu=tuple(float(v) for v in position),
        orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
        arrival_monotonic_ns=arrival_ns,
        received_wall_time_us=wall_us,
    )


def disarm(codec, now_ns=0):
    from pymavlink.dialects.v20 import common
    remote = common.MAVLink(None, srcSystem=1, srcComponent=1)
    heartbeat = common.MAVLink_heartbeat_message(
        type=common.MAV_TYPE_QUADROTOR,
        autopilot=common.MAV_AUTOPILOT_PX4,
        base_mode=0,
        custom_mode=0,
        system_status=common.MAV_STATE_STANDBY,
        mavlink_version=3,
    )
    codec.parse(heartbeat.pack(remote))
    codec._telemetry.heartbeat_last_ns = now_ns


def test_preview_then_latest_frame_sender_and_stale_recovery():
    app, vrpn, hub, codec = make_app()
    disarm(codec)
    set_pose(vrpn, 0)
    app.tick(monotonic_ns=0, wall_ns=1)
    assert hub.packets == []
    assert app.enable_mocap(monotonic_ns=0) is True
    app.tick(monotonic_ns=0, wall_ns=1)
    assert app.tx_count == 1
    assert app.snapshot().mocap_tx_state == "ON"
    message = codec.parse(hub.packets[-1])[0]
    assert message.get_type() == "ODOMETRY"
    assert (message.x, message.y, message.z) == (1.0, -2.0, -3.0)

    app.tick(monotonic_ns=16_666_667, wall_ns=2)
    assert app.tx_count == 2
    app.tick(monotonic_ns=200_000_000, wall_ns=3)
    assert app.tx_count == 2
    assert app.snapshot().mocap_tx_state == "STALE"

    set_pose(vrpn, 210_000_000)
    app.tick(monotonic_ns=210_000_000, wall_ns=4)
    assert app.tx_count == 3
    assert app.snapshot().mocap_tx_state == "ON"
    assert hub.qgc_connected is False


def test_enable_requires_fresh_disarmed_heartbeat():
    app, vrpn, hub, codec = make_app()
    set_pose(vrpn, 0)
    assert app.enable_mocap(monotonic_ns=0) is False
    disarm(codec, now_ns=0)
    assert app.enable_mocap(monotonic_ns=2_000_000_000) is False
    assert app.enable_mocap(monotonic_ns=0) is True


def test_ev_failure_is_independent_from_successful_transmission():
    app, vrpn, hub, codec = make_app()
    disarm(codec)
    set_pose(vrpn, 0)
    app.enable_mocap(monotonic_ns=0)
    app.tick(monotonic_ns=0, wall_ns=1)
    codec._telemetry.ev_active = False
    codec._telemetry.ev_intended = True
    snapshot = app.snapshot()
    assert snapshot.tx_count == 1
    assert "EV NOT ACTIVE" in snapshot.attention


def test_residual_requires_timesync_and_fresh_ekf_odometry():
    app, vrpn, hub, codec = make_app()
    disarm(codec)
    set_pose(vrpn, 0)
    app.tick(monotonic_ns=0, wall_ns=1)
    assert app.snapshot().residual_position is None
    app.timesync._status = TimesyncStatus(converged=True, offset_ns=0, rtt_ns=1, sample_count=3)
    codec._telemetry.ekf_position = (1.0, -2.0, -2.95)
    codec._telemetry.ekf_orientation_wxyz = (1.0, 0.0, 0.0, 0.0)
    codec._telemetry.last_message_ns["ODOMETRY"] = 0
    snapshot = app.snapshot()
    assert snapshot.residual_position is not None
    assert snapshot.residual_position[2] == 0.0


def test_close_stops_vrpn_hub_and_log():
    app, vrpn, hub, codec = make_app()
    app.close()
    assert vrpn.closed and hub.closed
