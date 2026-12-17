# External joint-angle command for the three Delta arm motors (e.g., from companion ROS 2 over DDS).
# Joint order follows training convention: [front_id1, left_rear_id2, right_rear_id3] in standard radians.

uint32 MESSAGE_VERSION = 0

uint64 timestamp # [us] Time since system start
uint32 sequence # Monotonically increasing command sequence number
uint8 mode # Command mode selector
uint8 MODE_POSITION = 0 # Track q_target[3]
uint8 MODE_HOLD = 1 # Hold current position
float32[3] q_target # [rad] Desired joint angles in standard radians

# TOPICS delta_arm_command
