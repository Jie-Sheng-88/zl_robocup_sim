# Multi-joint feedback state frame.
# Published periodically by robot_driver for control, RL, state_manager and other modules.

# Standard header; stamp is the feedback generation time, frame_id may be the robot base frame.
std_msgs/Header header

# State frame sequence number, used to detect dropped, reordered or duplicate state frames.
uint32 sequence
# trace_id of the last control command received/applied by the driver, used for command-feedback correlation.
uint64 last_command_trace_id
# control/hardware_commands.sequence last received/applied by the driver.
uint32 last_command_sequence

# List of joint states in this frame; recommended to follow the joint order in robot_joints.yaml.
JointState[] states
