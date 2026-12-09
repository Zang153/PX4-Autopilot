# UAV Delta Independent Policy Scheduling and Action Averaging Design

## Goal

Allow UAV Delta to select 100/200/400 Hz or another integer multiple of 100 Hz for policy forward passes while PX4 keeps its configured angular-velocity rate. Support both sample-count scheduling and independent periodic scheduling, and optionally average raw policy actions over each native GRU window before publishing motor commands.

## Compatibility

Existing configurations keep their behavior. `MC_UAVD_SCHED=0` selects sample scheduling, `MC_UAVD_CTRL_HZ=0` makes the policy rate equal the configured angular-velocity rate, and `MC_UAVD_ACT_AVG=0` disables output averaging. `MC_UAVD_GYRO_HZ` retains its existing role as the angular-velocity stream-rate override used by sample scheduling and diagnostics.

## Scheduling

The effective native GRU rate remains 100 Hz. Both backends use `native_divider = policy_rate / 100` and the existing RLtools native/intermediate executor. Only completed policy forward passes update action history.

The sample backend requires positive integral ratios `gyro_rate / policy_rate` and `policy_rate / 100`. It applies the first ratio through `SubscriptionCallbackWorkItem::set_required_updates()`, then calls the existing controller on every scheduled callback. Invalid combinations fail module initialization with a specific error.

The timer backend requires `policy_rate % 100 == 0` and `policy_rate <= gyro_rate`, but does not require an integer gyro-to-policy ratio. A dedicated `ScheduledWorkItem` in the rate-controller work queue invokes the existing controller through `ScheduleOnInterval()`. The angular-velocity callback is not registered in this mode; each timer tick copies the newest available sample and its timestamp. The same policy tick drives native steps, so action counts and action-history averaging stay deterministic. Missing or stale samples prevent the affected control cycle and are reported through status counters.

## Action averaging

`MC_UAVD_ACT_AVG=1` enables a causal moving average of the most recent `native_divider` raw actions. At 400/200/100 Hz this averages 4/2/1 actions, respectively, while preserving the selected output rate. The first valid action pre-fills the window to avoid startup ramps. Raw policy actions remain the `previous_action` input and remain in `uav_delta_input.action`; filtered actions are published in `uav_delta_input.applied_action` and sent through the existing motor remap. The filter is reset whenever the executor is reset.

This filter is an experiment in actuator-command smoothing, not a substitute for matching the training environment. It adds approximately 3.75 ms group delay at 400 Hz and 2.5 ms at 200 Hz. Motor-temperature and stability comparisons must account for that delay.

## Observability and safety

`uav_delta_status` reports the selected scheduler, configured rates, both dividers, latest observation age, skipped timer cycles, and whether action averaging is active. Existing stale-observation and arming checks remain in force. Timer scheduling never performs a burst of catch-up inferences. The existing checkpoint CRC, direct-actuator activation, motor remap, and native PX4 controllers are unchanged.

## Verification

Unit tests cover schedule validation, native-window action averaging, first-action initialization, and window rotation. PC2 SITL tests cover the unchanged default, sample-scheduled 100 Hz, timer-scheduled 100/200 Hz, and moving-average output. Each scenario checks successful mode registration, finite observations/actions, expected `uav_delta_input` and `vehicle_angular_velocity` rates, native/intermediate counts, and Stabilized arming with valid manual input. The CUAV target is compiled as a final cross-build. Hardware flight, motor-temperature, and physical ESC validation remain separate restrained-test activities.
