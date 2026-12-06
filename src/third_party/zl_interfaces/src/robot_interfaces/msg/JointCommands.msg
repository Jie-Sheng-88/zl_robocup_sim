# Multi-joint command frame.
# RL, rule controllers, debug tools, etc. should use this message to express one frame of joint-level commands.

# Standard header; stamp is used for command freshness checks, frame_id may follow the control-chain convention.
std_msgs/Header header

# End-to-end trace ID. Created by the command source and passed through by router/control/driver, used to correlate one control chain offline.
uint64 trace_id
# Output sequence number of the current publisher on the current topic, used to detect reordering, duplicates or dropped frames in this output stream.
uint32 sequence
# JointCommands.sequence of this frame's direct upstream. 0 if there is no upstream.
uint32 parent_sequence
# Command source, e.g. rl_manager, command_router, robot_control, rule_controller.
string source
# source of this frame's direct upstream. Empty string if there is no upstream.
string parent_source
# Current chain stage, e.g. desired, accepted, control_output, prepare_interp, timeout.
string stage

# Command frame type: NONE=0 (regular execution command), DAMPING=1 (damping command), PREPARE=2 (prepare-interpolation command), RUN=3 (model inference output).
uint8 TYPE_NONE=0
uint8 TYPE_ZERO_MOMENT=1
uint8 TYPE_DAMPING=2
uint8 TYPE_PREPARE=3
uint8 TYPE_RUN=4

# Command frame type; downstream (robot_control) chooses its handling strategy from it: PREPARE triggers multi-cycle interpolation, RUN/DAMPING are smoothed normally.
uint8 type

# Whether the current model's ankle joints are in serial space (true) or parallel space (false).
# robot_control combines this with ankle_env_parallel to decide whether a serial/parallel space conversion is needed.
bool ankle_in_series

# List of joint commands in this frame. The same joint_name must not appear twice in one frame.
JointCommand[] commands
