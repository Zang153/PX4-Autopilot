# One completed executor CONTROL step, including inactive (shadow) forwards.
# Both topics use the PX4 HRT clock. Source counters span activation resets.
uint64 timestamp                  # [us] Control cycle entry, before observation construction
uint64 timestamp_sample           # [us] Triggering gyro sample
uint64 inference_start            # [us] Immediately before the policy control wrapper
uint64 inference_end              # [us] Immediately after the policy control wrapper
uint64 command_timestamp          # [us] actuator_motors.timestamp on successful publication, otherwise zero
uint64 arm_timestamp_sample       # [us] Source sample of accepted q_actual, zero for RAPTOR or unstamped input
uint32 run_sequence               # Count of entered control cycles, including early exits
uint32 reset_sequence             # Count of executor resets, increments at init and activation
uint32 control_sequence           # One-based count of all completed control steps (wraps)
uint32 native_sequence            # Count of committed GRU steps (wraps)
uint32 control_interval_us        # Time since preceding control entry that produced a step, zero after reset
uint32 native_interval_us         # Latest interval between native steps, held on intermediate steps, zero until available
uint32 arm_sequence               # Sequence of the accepted q_actual, unused for RAPTOR
uint32 checkpoint_crc32           # PX4 crc32part of the loaded policy.tar, seed zero, see checkpoint_crc_valid
float32 timing_bias               # RLtools mean / expected interval for this step type, zero during warmup
float32 timing_jitter             # RLtools first out-of-bounds interval / expected, zero when none or warming up
float32[4] action                 # Clipped [-1, 1], policy rotor order, before PX4 remap [0,2,3,1]
float32[3] angular_velocity       # [rad/s] Triggering body rates, PX4 FRD
float32[3] reference_position     # [m] Effective local NED reference used by controller, including hover fallback
bool active                       # Policy selected to command motors
bool native_step                  # GRU state was committed on this step
bool checkpoint_crc_valid         # False for embedded policy or unreadable checksum
uint8 ORB_QUEUE_LENGTH = 4

# TOPICS uav_delta_control raptor_control
