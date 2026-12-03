# Standalone Mocap Link Ground Tool Design

Date: 2026-12-02

## Purpose

Build a standalone macOS ground tool under `Tools/mocap_link/` that receives VRPN tracker data directly, converts the measured rigid-body pose to PX4 NED/FRD external vision, sends MAVLink 2 `ODOMETRY` through OneWLink, shares the same wireless link with QGroundControl, and presents a purpose-built terminal experiment dashboard.

The aircraft carries only the CUAV 7-Nano and OneWLink. No onboard companion computer, ROS 2 runtime, Micro XRCE-DDS Agent, or `uav_ws` installation is required on the Mac.

## Approved Architecture

The Mac has two simultaneous network paths:

- A wired connection to the motion-capture network, initially VRPN server `192.168.20.46:3883`.
- A Wi-Fi connection to OneWLink, initially `192.168.2.1:14550`.

The Mac is an application-layer bridge, not a network router:

```text
VRPN server -> mocap_link -> OneWLink -> GPS2 -> PX4 vehicle_visual_odometry -> EKF2
                  |
                  +-> local QGroundControl endpoint
                  +-> terminal dashboard and session log
```

OneWLink remains on its stock firmware. The tool, rather than QGC or the mocap sender independently, owns the single upstream UDP association so downlink telemetry has a stable destination.

## Code Boundaries

Place host-side code in `Tools/mocap_link/` with a small Python package, a direct executable entry point, configuration example, tests, and usage documentation. Keep OneWLink as a named UDP profile rather than baking its addresses into the mocap conversion or protocol logic.

Use the PX4 Python environment and `pymavlink`. Use Python standard-library networking, threading, queue, curses, and logging facilities where practical. Do not add ROS 2, DDS, a GUI framework, or a general-purpose MAVLink router as dependencies.

The first version requires no PX4 firmware C++ change. PX4 GPS2 runs MAVLink at the OneWLink baud rate in Onboard mode. Configuration and verification of the physical flight controller are a separate operator step and are never triggered implicitly by starting the dashboard.

## Functional Components

### VRPN source

Implement a native VRPN tracker client that connects to the configured server, registers the requested rigid body, decodes tracker position and quaternion samples, and emits an immutable timestamped pose object. The implementation must handle VRPN connection setup, message framing, fragmented TCP reads, and malformed or unsupported messages without crashing the sender or dashboard.

The first version supports the tracker pose path used by the existing `sunray_zyx` experiment. Unsupported VRPN message types are ignored and counted rather than interpreted as poses.

Use local monotonic arrival time for freshness. VRPN source timestamps are preserved when available, but the tool must not claim that local arrival time measures one-way latency from the motion-capture server.

### Transform and validation

Port the existing `uav_mocap` FLU position to NED and FLU quaternion XYZW to NED/FRD WXYZ conventions into pure, independently tested functions. Reject non-finite positions, non-finite or zero quaternions, and unsupported frame representations. Normalize valid quaternions. Do not invent velocity or angular-velocity measurements.

Keep the configured FRD lever arm in the ground configuration. PX4 performs sensor-position compensation; the sender transmits the measured rigid-body pose without subtracting the lever arm.

### Mocap sender

Send MAVLink 2 `ODOMETRY` with `estimator_type=VISION`, local NED pose frame, body FRD child frame, unknown velocity fields, and covariance values from configuration. Maintain a separate tool-side sample sequence for logs and display. Start at 60 Hz by default and always send the latest valid frame rather than accumulating a backlog.

Require an explicit Enter action to enable mocap transmission. Link monitoring and QGC forwarding may run before transmission is enabled. A fresh disarmed PX4 heartbeat is required to enable it initially; the tool has no arming, mode-change, Offboard, or actuator command path.

Stop sending when VRPN data becomes stale. Recovery requires fresh valid data, and stale frames are never replayed. Losing QGC does not stop mocap transmission.

Implement MAVLink `TIMESYNC` and track convergence and round-trip time. Convert ground sample time to the PX4 time base only after synchronization. Until then, report that fusion-time alignment and residuals are unavailable rather than presenting a misleading timestamp or latency.

### Link hub and QGC sharing

Own one upstream UDP socket for OneWLink. Parse PX4 MAVLink telemetry for the dashboard, forward PX4 datagrams to the registered local QGC peer, and forward QGC datagrams upstream. Inject tool-originated `ODOMETRY` and `TIMESYNC` with a distinct MAVLink source identity.

Use one configured bootstrap QGC UDP peer so QGC can receive telemetry before its first uplink packet, then refresh that peer from valid MAVLink traffic and expire its connected state after inactivity. The example keeps QGC on `127.0.0.1:14561` while the tool listens on `127.0.0.1:14560`, avoiding both a same-Mac port conflict and QGC's direct association with OneWLink on the radio's default 14550 endpoint. Preserve packet boundaries and never forward a datagram back to its sender. Do not implement a general multi-radio routing daemon.

Parse at least heartbeat, current mode, attitude, local position, odometry, estimator status, estimator sensor-fusion status, battery status, system time, and timesync messages needed by the selected dashboard. Unknown messages may still be forwarded without being decoded for display.

### Dashboard

Provide a main page and a link-diagnostic page using a fixed terminal layout with text status labels, color when supported, and `NO_COLOR` support.

The main page contains:

- Armed state, flight mode, mocap TX state, and one actionable attention line.
- Independent VRPN, TX, FC, EV-active, and QGC states.
- VRPN server, rigid body, rate, sample age, converted NED position and yaw, TX rate, sequence, and dropped/stale counts.
- Fused NED position, velocity, RPY, body rates, EV intended/active, and estimator solution state.
- Fresh, time-aligned position and yaw residuals when both sides are valid.
- OneWLink endpoint, heartbeat age, link RTT, timesync state, QGC state, and concise controls.

The link page contains UDP rates, MAVLink parse errors, per-message rates and last-seen ages, timesync details, QGC peer activity, and recent connection or data-path events.

Do not display `FLIGHT READY`. Do not equate VRPN reception with transmission, or transmission with EKF fusion. Show overall EV intended/active from `ESTIMATOR_SENSOR_FUSION_STATUS`; do not fabricate separate position, height, and yaw fusion flags that this message does not carry. Show `N/A` for unavailable policy-specific or per-component state.

### Session record

Write a JSONL session record containing configuration identity, VRPN arrivals, mocap transmissions, PX4 telemetry summaries, link events, and warning transitions. Use local timestamps and sequence numbers so field tests can align input, output, fusion, and dropout events. Keep logs outside the source package and document the output path.

## Configuration

Use one YAML file with CLI overrides for essential endpoints. Include:

- VRPN server, port, rigid body, expected rate, and stale timeout.
- OneWLink upstream IP/port, local QGC listen address/port, and bootstrap QGC target address/port.
- Sender rate, MAVLink source IDs, covariance values, and disarmed-start requirement.
- FRD lever arm and expected `EKF2_EV_CTRL` display target.
- Dashboard refresh rate and session-log directory.

The example uses `192.168.20.46:3883`, `sunray_zyx`, `192.168.2.1:14550`, 60 Hz output, and the existing `[0, 0, -0.05] m` lever arm as an explicit value to verify, not a value inferred for future aircraft.

## Failure Behavior

- VRPN stale or invalid: mark input failed, stop new mocap transmission, and continue QGC forwarding.
- OneWLink or PX4 heartbeat stale: mark FC/link failed and retain local VRPN preview.
- TIMESYNC unconverged: continue link diagnosis, mark timestamps and residuals unavailable.
- EV inactive despite fresh transmission: report fusion failure separately from transport success.
- QGC absent or stale: show QGC offline without affecting mocap.
- Malformed VRPN or MAVLink data: count and report errors without crashing or forwarding invented measurements.
- Dashboard failure: stop mocap transmission during shutdown and close sockets cleanly.

## Verification

Automated tests use only local simulated peers:

- Transform, quaternion normalization, covariance, malformed input, and stale-data tests.
- VRPN handshake, fragmentation, message decoding, malformed packets, reconnect, and timeout tests.
- MAVLink `ODOMETRY` field tests, including `VISION`, NED/FRD, unknown velocity, sequence, and latest-frame behavior.
- TIMESYNC offset and convergence tests.
- Link-hub bidirectional forwarding, QGC learning/expiry, source isolation, and QGC-loss independence tests.
- Telemetry-to-dashboard model tests, EV active versus TX separation, residual gating, and `NO_COLOR` behavior.
- End-to-end simulated VRPN server to MAVLink receiver test proving that a source pose arrives as the expected PX4 `ODOMETRY` and that stale input stops new frames.

Run the package tests and relevant existing PX4 Python checks. Perform a local end-to-end run of the real CLI against simulated VRPN and MAVLink peers, including QGC forwarding and both dashboard pages in a pseudo-terminal.

Physical OneWLink communication, GPS2 configuration, QGC on macOS, real VRPN reception, PX4 EKF fusion, and UAV Delta behavior remain unverified until the user's no-propeller motion-capture-room test. The tool does not authorize arming or replace normal flight-mode and position-control checks.
