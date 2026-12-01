# Dual RAPTOR and UAV Delta Design

> Historical record for the first aircraft, 2026-11-27. Its external mode IDs and RC switch assignments were specific to that installation. For deployment on another aircraft, follow the [current commissioning guide](../../../src/modules/mc_uav_delta/SUNRAY_TEST.md).

## Goal

Enable RAPTOR and UAV Delta together in the existing Sunray fake-arm firmware while retaining PX4 Position mode. CH6 selects RAPTOR in the high position, Position in the middle, and UAV Delta in the low position.

## Architecture

Compile `mc_raptor`, `mc_uav_delta`, and `delta_arm_fake` into `cuav_7-nano_sunray_uav_delta`, with the real Dynamixel driver disabled. RAPTOR remains External Mode 1 and UAV Delta remains External Mode 2 through the existing mode-name hash mechanism. Only the active external controller publishes `actuator_motors`; Position mode restores the standard PX4 controller.

The fake-arm publisher remains at 50 Hz with all three angles fixed at positive `pi/2`. RAPTOR uses its independent 22-dimensional observation and checkpoint, while UAV Delta uses its 25-dimensional observation and checkpoint.

## Build and parameter changes

Change `CONFIG_MODULES_MC_RAPTOR` from `n` to `y` in `boards/cuav/7-nano/sunray_uav_delta.px4board`.

For the 4070 airframe defaults and deployment instructions, use:

```text
MC_RAPTOR_ENABLE=1
MC_RAPTOR_OFFB=0
MC_RAPTOR_INTREF=0
MC_UAVD_ENABLE=1
DELTA_FAKE_EN=1
```

The existing large aircraft retains `SYS_AUTOSTART=4001`, so these parameters must be applied explicitly after the dual-policy firmware is flashed. Do not change the large aircraft rotor geometry or output mapping.

CH6 uses the existing RC slot mapping:

```text
COM_FLTMODE6=100  # high: External Mode 1 / RAPTOR
COM_FLTMODE4=2    # middle: Position
COM_FLTMODE1=101  # low: External Mode 2 / UAV_DELTA
```

`MC_RAPTOR_OFFB=0` keeps RAPTOR as a separate external mode. `MC_RAPTOR_INTREF=0` disables the Lissajous internal-reference sequence for the initial hover comparison.

## Resources and failure handling

Both checkpoints remain separate on the SD card:

```text
/fs/microsd/raptor/policy.tar
/fs/microsd/uav_delta/policy.tar
```

Firmware FLASH usage must be confirmed by an ARM build. Both modules perform inference on angular-velocity callbacks even when inactive, so actual loop timing and CPU load require a subsequent on-hardware ground check. Missing checkpoints, failed checkpoint self-tests, stale observations, excessive loop latency, or incorrect external-mode registration block flight testing.

## Verification

- Re-run `unit-DeltaArmFake` and `unit-PolicyObservation` to ensure the down-90 fake-arm and observation behavior remain intact.
- Build `cuav_7-nano_sunray_uav_delta` without uploading.
- Verify that the generated configuration and ELF contain both `mc_raptor` and `mc_uav_delta`.
- Record FLASH usage and the firmware SHA-256.
- After a later flash, verify both checkpoint loads, both external-mode registrations, CH6 transitions while disarmed, finite observations/actions, and dual-inference timing before any flight.

## First flight sequence

Use Position for takeoff and hover. Test RAPTOR briefly, return to Position, then test UAV Delta briefly and return to Position. Do not switch directly between policies during the initial comparison. Keep the independent kill switch available and do not treat successful compilation as flight validation.
