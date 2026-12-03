# Standalone Mocap Link Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Deliver a standalone macOS Python tool that receives native VRPN tracker poses, sends PX4 external-vision MAVLink through OneWLink, shares the link with QGC, and displays experiment health without ROS 2.

**Architecture:** A small package under `Tools/mocap_link/` separates VRPN wire protocol, pose transformation, MAVLink encoding/telemetry, UDP forwarding, application state, terminal rendering, and the CLI. Local simulated VRPN, PX4, and QGC peers exercise the real network paths before the user's no-propeller hardware test.

**Tech Stack:** Python 3.10+, standard-library sockets/threading/curses, PyYAML, NumPy, pymavlink, pytest.

---

## File Structure

- `Tools/mocap_link/mocap_link/models.py`: immutable pose, telemetry, counters, and snapshot models.
- `Tools/mocap_link/mocap_link/config.py`: YAML loading, validation, CLI override application.
- `Tools/mocap_link/mocap_link/transform.py`: pure FLU-to-NED/FRD conversion and residual math.
- `Tools/mocap_link/mocap_link/vrpn_protocol.py`: VRPN cookie, message framing, name registration, tracker payload codec.
- `Tools/mocap_link/mocap_link/vrpn_client.py`: reconnecting TCP/UDP native VRPN client.
- `Tools/mocap_link/mocap_link/mavlink_link.py`: MAVLink parser, timesync, telemetry extraction, ODOMETRY encoder.
- `Tools/mocap_link/mocap_link/link_hub.py`: single upstream UDP socket, bootstrap QGC target, and learned QGC peer forwarding.
- `Tools/mocap_link/mocap_link/application.py`: latest-frame sender, freshness gates, state, logging, lifecycle.
- `Tools/mocap_link/mocap_link/dashboard.py`: pure main/link-page rendering and curses input loop.
- `Tools/mocap_link/mocap_link/session_log.py`: JSONL session records.
- `Tools/mocap_link/mocap_link/cli.py`: direct CLI entry point.
- `Tools/mocap_link/mocap_link.py`: executable repository-script shim.
- `Tools/mocap_link/config.example.yaml`: documented OneWLink and VRPN example.
- `Tools/mocap_link/tests/`: unit and local integration tests, including simulated peers.
- `Tools/mocap_link/README.md`: installation, PX4 setup, operation, and no-propeller verification.

### Task 1: Configuration, Models, and Transform

**Files:** Create `models.py`, `config.py`, `transform.py`, `config.example.yaml`, `tests/test_config.py`, `tests/test_transform.py`.

- [x] Write failing tests that load the example, reject invalid rates/timeouts/lever arms, verify FLU position `(x,y,z) -> (x,-y,-z)`, verify quaternion conversion against the existing `uav_mocap` formulas, reject zero/non-finite quaternions, and verify residual lever-arm rotation.

```python
def test_identity_flu_pose_becomes_ned_frd():
    pose = convert_pose(PoseSample(0, 0, 0, (1, 2, 3), (0, 0, 0, 1), 0, 0))
    assert pose.position == (1.0, -2.0, -3.0)
    assert pose.orientation_wxyz == (1.0, 0.0, -0.0, -0.0)
```

- [x] Run `.venv/bin/python -m pytest Tools/mocap_link/tests/test_config.py Tools/mocap_link/tests/test_transform.py -q` from the repository root and confirm import/behavior failures.
- [x] Implement frozen dataclasses, strict configuration defaults and YAML overrides, and the pure conversion functions. Keep the example values `192.168.20.46:3883`, `sunray_zyx`, `192.168.2.1:14550`, 60 Hz, and lever arm `[0,0,-0.05]` explicit.
- [x] Re-run the two test files and confirm PASS. Record the checkpoint without creating a git commit because no commit was requested.

### Task 2: VRPN Wire Protocol Codec

**Files:** Create `vrpn_protocol.py`, `tests/test_vrpn_protocol.py`.

- [x] Write failing codec tests for the 24-byte cookie, sender/type/UDP descriptions, fragmented TCP messages, multiple messages in one UDP datagram, remote-to-local name mapping, and the 64-byte `Pos_Quat` payload.

```python
packet = pack_message(-2, 0, pack_name("vrpn_Tracker Pos_Quat"))
assert unpack_messages(packet)[0].type_id == -2
payload = pack_tracker_pose(0, (1, 2, 3), (0, 0, 0, 1))
sensor, position, quaternion = unpack_tracker_pose(payload)
assert len(payload) == 64 and position == (1.0, 2.0, 3.0)
```

- [x] Run the codec tests and confirm the module is absent.
- [x] Implement network-big-endian framing: 20-byte base header padded to 24 bytes, payload length excluding padding, payload padded to eight bytes, `>ii7d` tracker payloads, cookie prefix `vrpn: ver. 07.`, and description IDs `-1`, `-2`, `-3`.
- [x] Re-run the codec tests and confirm PASS. Record the checkpoint without a commit.

### Task 3: Reconnecting Native VRPN Client and Simulated Server

**Files:** Create `vrpn_client.py`, `tests/vrpn_server.py`, `tests/test_vrpn_client.py`.

- [x] Write a local simulated VRPN server that exchanges cookies, reads client descriptions, advertises `sunray_zyx` and `vrpn_Tracker Pos_Quat`, learns the client's UDP endpoint, and emits poses. Write failing tests for TCP and UDP reception, fragmented handshake data, stale status, malformed payload rejection, and reconnect after server disconnect.

```python
with SimulatedVrpnServer("sunray_zyx", udp=True) as server:
    client = VrpnClient("127.0.0.1", server.port, "sunray_zyx", stale_after_s=0.1)
    client.start()
    server.emit_pose((1, 2, 3), (0, 0, 0, 1))
    pose = client.latest_pose(timeout_s=1)
    assert pose.position_flu == (1.0, 2.0, 3.0)
    client.close()
```

- [x] Run `.venv/bin/python -m pytest Tools/mocap_link/tests/test_vrpn_client.py -q` and confirm the client is missing.
- [x] Implement the reconnecting client with a bounded handshake timeout, nonblocking polled sockets, stream reassembly, remote name maps, monotonic arrival timestamps, latest-pose state, parse counters, and clean close. Do not use ROS 2 or an external VRPN library.
- [x] Re-run client and codec tests and confirm PASS. Record the checkpoint without a commit.

### Task 4: MAVLink Telemetry, ODOMETRY, and TIMESYNC

**Files:** Create `mavlink_link.py`, `tests/test_mavlink_link.py`.

- [x] Write failing tests that inspect an actual pymavlink `ODOMETRY` packet for `MAV_ESTIMATOR_TYPE_VISION`, `MAV_FRAME_LOCAL_NED`, `MAV_FRAME_BODY_FRD`, converted pose, covariance, NaN velocities, and increasing tool sample sequence. Add heartbeat disarmed decoding, EV intended/active extraction, fused odometry extraction, and timesync offset/convergence tests.

```python
msg = codec.encode_odometry(converted, sample_sequence=7)
assert msg.estimator_type == mavutil.mavlink.MAV_ESTIMATOR_TYPE_VISION
assert msg.frame_id == mavutil.mavlink.MAV_FRAME_LOCAL_NED
assert msg.child_frame_id == mavutil.mavlink.MAV_FRAME_BODY_FRD
assert math.isnan(msg.vx) and msg.quality == 100
```

- [x] Run the MAVLink tests and confirm the module is absent.
- [x] Implement a pymavlink development-dialect codec and telemetry reducer. Use `time_usec` in the synchronized remote time base, answer `TIMESYNC` using `(tc1=0, ts1=<local MAC time>)`, track RTT and offset, and expose freshness without claiming source-to-EKF one-way latency.
- [x] Re-run the MAVLink and transform tests and confirm PASS. Record the checkpoint without a commit.

### Task 5: OneWLink UDP Hub and QGC Sharing

**Files:** Create `link_hub.py`, `tests/test_link_hub.py`.

- [x] Use three local UDP sockets to simulate OneWLink/PX4, the hub, and QGC. Write failing tests for upstream telemetry forwarded to QGC, QGC packets forwarded upstream, valid-QGC learning and expiry, no echo loops, tool-packet injection, and continued injection after QGC expires.

```python
hub.poll(0.01)
hub.inject_mavlink(odometry_packet)
assert px4.recv_packet() == odometry_packet
hub.poll(0.01)
assert qgc.recv_packet() == px4_telemetry_packet
```

- [x] Run the hub tests and confirm forwarding is unimplemented.
- [x] Implement one nonblocking upstream socket, one local QGC bind socket, MAVLink validation before learning a peer, datagram-boundary preservation, source isolation, byte/message counters, and clean close.
- [x] Re-run hub and MAVLink tests and confirm PASS. Record the checkpoint without a commit.

### Task 6: Application State and Latest-Frame Sender

**Files:** Create `application.py`, `session_log.py`, `tests/test_application.py`, `tests/test_session_log.py`.

- [x] Write failing tests for preview-at-start, Enter requiring a fresh disarmed heartbeat, 60 Hz latest-only scheduling, no stale replay, automatic fresh-frame recovery, QGC independence, independent TX-versus-EV status, residual gating on timesync/freshness, and clean shutdown. Add JSONL schema and flush/reopen tests.

```python
app.enable_mocap()
app.on_vrpn_pose(pose_at(0.0))
app.tick(now=1.0 / 60)
assert app.tx_count == 1
app.tick(now=1.0)
assert app.tx_count == 1
assert app.snapshot().mocap_tx_state == "STALE"
```

- [x] Run application tests and confirm the state machine is absent.
- [x] Implement a bounded application orchestrator and thread-safe immutable snapshots. Keep network I/O out of rendering. Maintain input/output/fusion counters independently and emit JSONL events without logging every dashboard refresh.
- [x] Re-run application and session-log tests and confirm PASS. Record the checkpoint without a commit.

### Task 7: Terminal Dashboard and CLI

**Files:** Create `dashboard.py`, `cli.py`, `mocap_link.py`, `tests/test_dashboard.py`, `tests/test_cli.py`.

- [x] Write failing pure-render tests for the main and link pages, armed/mode/TX summary, VRPN/TX/FC/EV/QGC separation, unavailable residual display, no `FLIGHT READY`, narrow terminals, `NO_COLOR`, Enter/L/Q controls, and CLI `--check-config` output.

```python
text = render_main(snapshot, width=110, color=False)
for required in ("MOCAP", "TX ODOMETRY", "EV active", "QGC", "TIMESYNC"):
    assert required in text
assert "FLIGHT READY" not in text
```

- [x] Run dashboard and CLI tests and confirm the renderer is absent.
- [x] Implement pure text rendering, curses input/lifecycle, configuration summary, direct script execution, and fatal-error exit codes. The curses wrapper must always stop sender threads and close sockets on exit.
- [x] Re-run dashboard, CLI, and application tests and confirm PASS. Record the checkpoint without a commit.

### Task 8: Real CLI End-to-End Simulation and Hardware Runbook

**Files:** Create `tests/test_end_to_end.py`, `README.md`; modify no flight-controller source.

- [x] Write a failing end-to-end test connecting the real VRPN client, application, MAVLink codec, UDP hub, simulated QGC, and simulated PX4. Assert that a FLU pose becomes the expected `VISION`/`NED`/`FRD` MAVLink packet, QGC receives PX4 telemetry, stale VRPN stops frames, and EV-active display remains independent.

```python
server.emit_pose((1, 2, 3), (0, 0, 0, 1))
msg = px4.next_message("ODOMETRY", timeout_s=1)
assert (msg.x, msg.y, msg.z) == (1.0, -2.0, -3.0)
server.stop_pose()
assert px4.count_messages("ODOMETRY", after_s=0.2) == 0
```

- [x] Run the end-to-end test and repair only demonstrated integration defects while preserving unit-test boundaries.
- [x] Document installation with `.venv`, `python Tools/mocap_link/mocap_link.py --config ...`, OneWLink Wi-Fi, wired VRPN, GPS2 `/dev/ttyS6`, explicit 921600-baud verification, MAVLink Onboard mode, QGC endpoint, controls, logs, and no-propeller acceptance steps. State that actual OneWLink/VRPN/EKF/UAV Delta behavior is not verified by simulation.
- [x] Run `.venv/bin/python -m pytest Tools/mocap_link/tests -q`, `.venv/bin/python Tools/mocap_link/mocap_link.py --config Tools/mocap_link/config.example.yaml --check-config`, relevant existing `Tools/dxl_arm` tests, and `git diff --check`. Confirm all PASS and inspect `git status` for unintended artifacts.
- [x] Exercise the actual CLI in a pseudo-terminal against simulated peers, capture both dashboard pages, remove generated test logs/caches not needed for delivery, and report exactly which hardware checks remain for the user.
