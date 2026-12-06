# Feedback state of a single logical joint.
# robot_driver should convert hardware feedback into this unified format before publishing, so upper layers do not depend on vendor protocol fields.

# Joint OK.
uint8 JOINT_ERR_NONE=0
# Low-level motor_error alarm from the motor or driver; see the raw motor_error code for the cause.
uint8 JOINT_ERR_MOTOR_WARN=1
# Feedback angle/position state is invalid. Kept for interface compatibility; the current runtime chain does not generate this error code.
uint8 JOINT_ERR_INVALID_ANGLE_STATE=2
# Target position, velocity or torque command exceeds the configured limit; currently treated as a warning and the command is still sent.
uint8 JOINT_ERR_INVALID_ANGLE_CMD=3
# Zero position missing or zero-point state abnormal.
uint8 JOINT_ERR_ZERO_ABSENCE=4


# Unique joint name; must match the name field in robot_joints.yaml.
string joint_name

# Current position: rad for revolute joints, m for prismatic joints.
float32 position
# Current velocity: rad/s for revolute joints, m/s for prismatic joints.
float32 velocity
# Current torque/force: Nm for revolute joints, N for prismatic joints.
float32 effort
# Motor temperature in degrees Celsius. 0 when unavailable.
float32 motor_temp
# Motor driver MOS temperature in degrees Celsius. 0 when unavailable.
float32 mos_temp
# Low-level motor driver fault code, read directly from Encos/EtherCAT without mapping.
uint8 motor_error

# Whether the joint is currently enabled.
bool enabled
# Current joint error code, one of the JOINT_ERR_* constants.
uint8 joint_error
# Human-readable error description; may be an empty string when there is no error.
string error_message
