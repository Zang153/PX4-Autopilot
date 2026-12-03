import math
import struct

import pytest

from mocap_link.mavlink_link import (
    ESTIMATOR_SENSOR_FUSION_STATUS_ID,
    EV_INDEX,
    MavlinkCodec,
    TimesyncTracker,
)
from mocap_link.models import ConvertedPose
from pymavlink.dialects.v20 import common


def pose():
    nan = (math.nan,) * 3
    return ConvertedPose(
        source_time_us=123456,
        arrival_monotonic_ns=1,
        received_wall_time_us=2,
        position=(1.0, -2.0, -3.0),
        orientation_wxyz=(1.0, 0.0, 0.0, 0.0),
        velocity=nan,
        angular_velocity=nan,
        position_variance=(0.0004,) * 3,
        orientation_variance=(0.0025,) * 3,
    )


def test_odometry_packet_uses_px4_visual_odometry_contract():
    codec = MavlinkCodec(source_system=255, source_component=190)
    first = codec.encode_odometry(pose(), sample_sequence=7, time_us=123456)
    second = codec.encode_odometry(pose(), sample_sequence=8, time_us=123456)
    first_msg = codec.parse(first)[0]
    second_msg = codec.parse(second)[0]
    assert first_msg.get_type() == "ODOMETRY"
    assert first_msg.estimator_type == common.MAV_ESTIMATOR_TYPE_VISION
    assert first_msg.frame_id == common.MAV_FRAME_LOCAL_NED
    assert first_msg.child_frame_id == common.MAV_FRAME_BODY_FRD
    assert (first_msg.x, first_msg.y, first_msg.z) == (1.0, -2.0, -3.0)
    assert first_msg.q == [1.0, 0.0, 0.0, 0.0]
    assert math.isnan(first_msg.vx)
    assert first_msg.quality == 100
    assert first_msg.pose_covariance[0] == pytest.approx(0.0004)
    assert first_msg.pose_covariance[6] == pytest.approx(0.0004)
    assert first_msg.pose_covariance[11] == pytest.approx(0.0004)
    assert first_msg.pose_covariance[20] == pytest.approx(0.0025)
    assert first_msg.get_seq() != second_msg.get_seq()


def test_link_messages_use_component_zero_but_odometry_keeps_source_component():
    codec = MavlinkCodec(source_system=255, source_component=190)
    heartbeat = codec.parse(codec.encode_heartbeat())[0]
    odometry = codec.parse(codec.encode_odometry(pose(), sample_sequence=1, time_us=123456))[0]
    assert heartbeat.get_srcComponent() == 0
    assert odometry.get_srcComponent() == 190


def test_estimator_sensor_fusion_status_is_decoded_from_real_mavlink_v2_frame():
    codec = MavlinkCodec()
    remote = common.MAVLink(None, srcSystem=1, srcComponent=1)
    message_class = common.mavlink_map[ESTIMATOR_SENSOR_FUSION_STATUS_ID]
    intended = [0] * 9
    active = [0] * 9
    intended[EV_INDEX] = 1
    active[EV_INDEX] = 1
    ratios = [math.nan] * 9
    packet = message_class(intended, active, ratios).pack(remote)
    message = codec.parse(packet)[0]
    assert message.get_type() == "ESTIMATOR_SENSOR_FUSION_STATUS"
    assert message.intended[EV_INDEX] == 1
    assert message.active[EV_INDEX] == 1
    telemetry = codec.telemetry()
    assert telemetry.ev_intended is True
    assert telemetry.ev_active is True


def test_heartbeat_and_vehicle_odometry_update_telemetry():
    codec = MavlinkCodec()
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
    assert codec.telemetry().armed is False
    heartbeat.base_mode = common.MAV_MODE_FLAG_SAFETY_ARMED
    codec.parse(heartbeat.pack(remote))
    assert codec.telemetry().armed is True


def test_radio_heartbeat_does_not_overwrite_px4_autopilot_state():
    codec = MavlinkCodec()
    remote = common.MAVLink(None, srcSystem=1, srcComponent=1)
    autopilot_heartbeat = common.MAVLink_heartbeat_message(
        type=common.MAV_TYPE_QUADROTOR,
        autopilot=common.MAV_AUTOPILOT_PX4,
        base_mode=0,
        custom_mode=50593792,
        system_status=common.MAV_STATE_STANDBY,
        mavlink_version=3,
    )
    codec.parse(autopilot_heartbeat.pack(remote))
    radio_heartbeat = common.MAVLink_heartbeat_message(
        type=18,
        autopilot=common.MAV_AUTOPILOT_INVALID,
        base_mode=1,
        custom_mode=0,
        system_status=common.MAV_STATE_ACTIVE,
        mavlink_version=3,
    )
    codec.parse(radio_heartbeat.pack(common.MAVLink(None, srcSystem=1, srcComponent=68)))
    telemetry = codec.telemetry()
    assert telemetry.armed is False
    assert telemetry.custom_mode == 50593792
    assert telemetry.radio_heartbeat_last_ns > 0


def test_multiple_mavlink_frames_in_one_udp_datagram_are_all_decoded():
    codec = MavlinkCodec()
    remote = common.MAVLink(None, srcSystem=1, srcComponent=1)
    heartbeat = common.MAVLink_heartbeat_message(
        type=common.MAV_TYPE_QUADROTOR,
        autopilot=common.MAV_AUTOPILOT_PX4,
        base_mode=0,
        custom_mode=0,
        system_status=common.MAV_STATE_STANDBY,
        mavlink_version=3,
    )
    attitude = common.MAVLink_attitude_message(
        time_boot_ms=1000,
        roll=0.1,
        pitch=0.2,
        yaw=0.3,
        rollspeed=0.0,
        pitchspeed=0.0,
        yawspeed=0.0,
    )
    messages = codec.parse(heartbeat.pack(remote) + attitude.pack(remote))
    assert [message.get_type() for message in messages] == ["HEARTBEAT", "ATTITUDE"]
    assert codec.telemetry().armed is False
    assert codec.telemetry().rpy_deg is not None


def test_timesync_handles_fc_request_and_converges_on_our_requests():
    codec = MavlinkCodec()
    sync = TimesyncTracker(codec, required_samples=3)
    remote = common.MAVLink(None, srcSystem=1, srcComponent=1)
    request = common.MAVLink_timesync_message(tc1=0, ts1=123456)
    reply, _ = sync.handle(request, arrival_wall_ns=1_000_000_000, monotonic_ns=10)
    reply_msg = codec.parse(reply)[0]
    assert reply_msg.tc1 == 1_000_000
    assert reply_msg.ts1 == 123456

    for index in range(3):
        sent_ns = 2_000_000_000 + index * 10_000_000
        request_packet = sync.request(sent_ns)
        request_msg = codec.parse(request_packet)[0]
        response = common.MAVLink_timesync_message(tc1=500_000 + index * 10_000, ts1=request_msg.ts1)
        _, status = sync.handle(response, arrival_wall_ns=sent_ns + 10_000_000, monotonic_ns=20 + index)
        assert status.rtt_ns == 10_000_000
    assert status.converged is True
    assert status.sample_count == 3
    expected_offset = 500_000_000 + 5_000_000 - 2_010_000_000
    assert status.offset_ns == expected_offset
    assert sync.remote_time_us(2_010_000_000) == 505_000
