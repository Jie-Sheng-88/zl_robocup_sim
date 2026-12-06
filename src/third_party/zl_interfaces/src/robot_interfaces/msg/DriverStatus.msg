# Driver status message.
# robot_driver normalizes vendor/bus-specific details and publishes this message for the state machine and diagnostics.

# Driver status unknown; usually means the node just started or has not yet received a valid hardware/simulated state.
uint8 STATUS_UNKNOWN=0
# Driver offline, e.g. real hardware unreachable or not initialized.
uint8 STATUS_OFFLINE=1
# Driver online; interface available.
uint8 STATUS_ONLINE=2
# Driver running degraded, e.g. some joints unavailable but the system can still enter a restricted mode.
uint8 STATUS_DEGRADED=3
# Driver fault; the state machine will enter FAULT.
uint8 STATUS_FAULT=4

# Standard header; stamp is the status generation time, frame_id may be the driver or robot base frame.
std_msgs/Header header

# Current driver status, one of the STATUS_* constants.
uint8 status
# Human-readable status description for logs/diagnostics.
string status_message

# Whether the driver side detected a fault. Used by the state machine to quickly decide FAULT.
bool fault_active
# Whether driver communication is online.
bool online

# Total number of joints that should be managed according to the configuration.
uint32 total_joints
# Number of joints currently enabled or active.
uint32 active_joints
# Number of joints currently reporting a fault.
uint32 faulted_joints
# Names of the currently faulted joints; names must match the name field in robot_joints.yaml.
string[] faulted_joint_names
