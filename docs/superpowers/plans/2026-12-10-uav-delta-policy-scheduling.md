# UAV Delta Policy Scheduling Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add independently selectable sample and timer policy schedulers plus optional native-window action averaging to UAV Delta.

**Architecture:** A pure scheduling configuration helper feeds two backends in `UavDelta::init()`. Sample scheduling gates the existing gyro callback; timer scheduling uses a dedicated periodic work item and the newest sample. A separate bounded moving-average filter processes raw actions without changing the policy's previous-action input.

**Tech Stack:** PX4/NuttX, C++17, uORB, RLtools, GoogleTest, Gazebo SITL, ARM GCC.

---

### Task 1: Scheduling configuration and action filter

**Files:**
- Create: `src/modules/mc_uav_delta/policy/scheduling.hpp`
- Create: `src/modules/mc_uav_delta/policy/action_filter.hpp`
- Test: `src/modules/mc_uav_delta/PolicyObservationTest.cpp`

- [ ] **Step 1: Add failing tests**

Add GoogleTest cases proving these exact configurations: 400→400 uses dividers 1/4, 400→200 uses 2/2, 400→100 uses 4/1, and 800→100 uses 8/1. Prove sample mode rejects 500→200 and timer mode accepts it. Add filter checks showing 400 Hz averages four actions, 200 Hz averages two, 100 Hz bypasses averaging, and the first action pre-fills the window.

- [ ] **Step 2: Run tests and confirm the new symbols are missing**

Run: `make tests TESTFILTER=PolicyObservation`
Expected: compilation fails because `ScheduleConfig`, `makeScheduleConfig`, and `ActionMovingAverage` do not exist.

- [ ] **Step 3: Implement the pure helpers**

Define `SchedulerMode { Sample, Timer }`, `ScheduleConfig { policy_rate_hz, imu_divider, native_divider, period_us }`, and `makeScheduleConfig(gyro_rate_hz, requested_policy_hz, mode, output)`. Return false for non-positive rates, rates not divisible by 100 Hz, a policy faster than the gyro in sample mode, or a non-integral sample divider. A zero requested policy rate selects the gyro rate. Implement a fixed-capacity `ActionMovingAverage` with `configure(native_divider)`, `reset()`, and `push(raw, filtered)`; support dividers through 32 and pre-fill on the first push.

- [ ] **Step 4: Run focused tests**

Run: `make tests TESTFILTER=PolicyObservation`
Expected: all `PolicyObservationTest` cases pass.

- [ ] **Step 5: Commit**

```bash
git add src/modules/mc_uav_delta/policy/scheduling.hpp src/modules/mc_uav_delta/policy/action_filter.hpp src/modules/mc_uav_delta/PolicyObservationTest.cpp
git commit -m "feat: add UAV Delta scheduling primitives"
```

### Task 2: Integrate both schedulers and optional averaging

**Files:**
- Modify: `src/modules/mc_uav_delta/mc_uav_delta.hpp`
- Modify: `src/modules/mc_uav_delta/mc_uav_delta.cpp`
- Modify: `src/modules/mc_uav_delta/module.yaml`
- Modify: `msg/versioned/UavDeltaInput.msg`
- Modify: `msg/versioned/UavDeltaStatus.msg`

- [ ] **Step 1: Add parameters and diagnostics**

Add `MC_UAVD_SCHED` (0 sample, 1 timer), `MC_UAVD_POLICY_HZ` (0 follows gyro, otherwise an integer multiple of 100 Hz), and `MC_UAVD_ACT_AVG` (boolean). Keep all defaults backward-compatible. Add `applied_action[4]` to the input log and scheduler/divider/age/skip diagnostics to status.

- [ ] **Step 2: Initialize the selected backend**

Compute `ScheduleConfig` during `init()`. Sample mode configures `set_required_updates(imu_divider)` and registers the gyro callback. Timer mode leaves that callback unregistered and starts a nested periodic work item in `rate_ctrl`. Both set `force_sync_native = native_divider`. The existing `Run()` remains the common controller and is called by the selected work item. Exit clears both schedules.

- [ ] **Step 3: Apply native-window averaging only to motor commands**

Keep `input.action`, `previous_action`, and `PolicyControlLog.action` raw. Write the filtered or raw result to `input.applied_action`, then use that result in the existing motor normalization and `[0,2,3,1]` remap. Reset the filter with the executor. Enforce the existing observation freshness checks on every timer tick and count skipped timer cycles without publishing a new action.

- [ ] **Step 4: Build host and CUAV targets**

Run: `make px4_sitl_sunray_uav_delta`
Run: `make cuav_7-nano_sunray_uav_delta`
Expected: both complete with no new warnings or errors.

- [ ] **Step 5: Commit**

```bash
git add src/modules/mc_uav_delta msg/versioned/UavDeltaInput.msg msg/versioned/UavDeltaStatus.msg
git commit -m "feat: add selectable UAV Delta policy schedulers"
```

### Task 3: End-to-end verification and documentation

**Files:**
- Modify: `src/modules/mc_uav_delta/SUNRAY_TEST.md`

- [ ] **Step 1: Verify unchanged default behavior**

Run the existing Gazebo Sunray scenario with valid MAVLink manual input and slot-0 policy. Confirm 500 Hz angular velocity and `uav_delta_input`, native ratio 5, `can_arm=true`, finite actions, and successful Stabilized arming.

- [ ] **Step 2: Verify sample and timer modes independently**

For sample 100 Hz, confirm a five-sample gate in SITL and native/intermediate ratio 1/0. For timer 100 and 200 Hz, confirm the corresponding `uav_delta_input` rates while angular velocity remains 500 Hz. Enable averaging and confirm `applied_action` is the expected mean of raw actions and motor commands use it. Confirm stale samples do not produce new commands.

- [ ] **Step 3: Document operation and hardware limits**

Document parameter examples, default compatibility, added delay, diagnostic fields, PC2 verification evidence, and the requirement for restrained motor-temperature tests before flight.

- [ ] **Step 4: Run final checks and inspect the diff**

Run: `make tests TESTFILTER=PolicyObservation`
Run: `git diff --check sunray-uav-delta-test..HEAD`
Run: `git status --short`
Expected: focused tests pass, no whitespace errors, and no unintended files.

- [ ] **Step 5: Commit and integrate**

```bash
git add src/modules/mc_uav_delta/SUNRAY_TEST.md docs/superpowers/specs/2026-12-10-uav-delta-policy-scheduling-design.md docs/superpowers/plans/2026-12-10-uav-delta-policy-scheduling.md
git commit -m "docs: describe UAV Delta scheduling verification"
git checkout sunray-uav-delta-test
git merge --ff-only feat/uavd-policy-scheduling
git push origin sunray-uav-delta-test
```
