# Dual RAPTOR and UAV Delta Implementation Plan

> Historical record for the first aircraft, 2026-11-27. Its external mode IDs and RC switch assignments were specific to that installation. For deployment on another aircraft, follow the [current commissioning guide](../../../src/modules/mc_uav_delta/SUNRAY_TEST.md).

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [x]`) syntax for tracking.

**Goal:** Build the Sunray down-90 fake-arm firmware with RAPTOR and UAV Delta enabled simultaneously and document the CH6 RAPTOR/Position/UAV Delta mapping.

**Architecture:** Enable `mc_raptor` in the existing Sunray build without changing the established UAV Delta, fake-arm, policy, or motor-mapping code. RAPTOR and UAV Delta register separate external modes and only publish actuator commands when their own mode is active.

**Tech Stack:** PX4/NuttX, Kconfig/CMake, C++, uORB, GoogleTest, Ninja, ARM GCC.

---

### Task 1: Enable RAPTOR in the Sunray build and airframe defaults

**Files:**
- Modify: `boards/cuav/7-nano/sunray_uav_delta.px4board`
- Modify: `ROMFS/px4fmu_common/init.d/airframes/4070_sunray_150_uav_delta`

- [x] **Step 1: Compile RAPTOR into the target**

Change the board line to:

```text
CONFIG_MODULES_MC_RAPTOR=y
```

Keep `CONFIG_DRIVERS_DXL_ARM=n`, `CONFIG_MODULES_DELTA_ARM_FAKE=y`, and `CONFIG_MODULES_MC_UAV_DELTA=y` unchanged.

- [x] **Step 2: Set explicit dual-controller defaults**

Add these defaults beside the existing UAV Delta defaults in the 4070 airframe:

```sh
param set-default MC_RAPTOR_ENABLE 1
param set-default MC_RAPTOR_OFFB 0
param set-default MC_RAPTOR_INTREF 0
```

Do not change rotor positions, `SYS_AUTOSTART`, or output functions.

### Task 2: Update deployment and acceptance documentation

**Files:**
- Modify: `src/modules/mc_uav_delta/SUNRAY_TEST.md`

- [x] **Step 1: Document both policy files**

Document that the build contains RAPTOR and UAV Delta and that both SD-card files are required:

```text
/fs/microsd/raptor/policy.tar
/fs/microsd/uav_delta/policy.tar
```

Include the upload command for the RAPTOR checkpoint and retain the UAV Delta upload command. Note that the S0 UAV Delta checkpoint must match the current source artifact.

- [x] **Step 2: Document the CH6 mapping and runtime checks**

Document:

```text
COM_FLTMODE6=100  # high: RAPTOR / External 1
COM_FLTMODE4=2    # middle: Position
COM_FLTMODE1=101  # low: UAV Delta / External 2
```

Also document `MC_RAPTOR_ENABLE=1`, `MC_RAPTOR_OFFB=0`, `MC_RAPTOR_INTREF=0`, `commander status`, `mc_raptor status`, `mc_uav_delta status`, `cpuload`, and the Position-between-policies first-flight sequence.

### Task 3: Run focused regression tests

**Files:**
- Test: `src/modules/delta_arm_fake/DeltaArmFakeTest.cpp`
- Test: `src/modules/mc_uav_delta/PolicyObservationTest.cpp`

- [x] **Step 1: Run fake-arm verification**

Run:

```bash
ninja -C build/px4_sitl_test unit-DeltaArmFake
build/px4_sitl_test/unit-DeltaArmFake
```

Expected: `DownStateMatchesObservationContract` passes with all three values equal to `1.5707964`.

- [x] **Step 2: Run observation verification**

Run:

```bash
ninja -C build/px4_sitl_test unit-PolicyObservation
build/px4_sitl_test/unit-PolicyObservation
```

Expected: all five tests pass. If AppleClang stops on the already-known RL Tools `-Wcast-align` diagnostic, temporarily remove that warning only for the host test build, run the test, and restore the CMake file before the final ARM build.

### Task 4: Build and inspect the dual-policy firmware

**Files:**
- Build output: `build/cuav_7-nano_sunray_uav_delta/cuav_7-nano_sunray_uav_delta.px4`

- [x] **Step 1: Build without uploading**

Run:

```bash
make cuav_7-nano_sunray_uav_delta
```

Expected: the build exits successfully and writes the `.px4` package. Do not clean, upload, arm, or download simulation dependencies.

- [x] **Step 2: Verify both modules and record resources**

Check that `build/cuav_7-nano_sunray_uav_delta/.config` contains:

```text
CONFIG_MODULES_MC_RAPTOR=y
CONFIG_MODULES_MC_UAV_DELTA=y
CONFIG_MODULES_DELTA_ARM_FAKE=y
```

Check the ELF for `mc_raptor_main` and `mc_uav_delta_main`, record FLASH usage, compute the firmware SHA-256, run `git diff --check`, and inspect `git status --short`. Leave all source and documentation changes uncommitted for review.
