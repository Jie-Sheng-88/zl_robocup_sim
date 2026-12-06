# Command for a single logical joint.
# This message describes upper-level control intent and contains no hardware mapping fields such as motor_id, slave_id or channel number.

# Unique joint name; must match the name field in robot_joints.yaml.
string joint_name

# Target position: rad for revolute joints, m for prismatic joints.
float32 position
# Target velocity: rad/s for revolute joints, m/s for prismatic joints.
float32 velocity
# Target torque/force: Nm for revolute joints, N for prismatic joints.
float32 effort

# Position-loop proportional gain. May be 0, must not be negative.
float32 kp
# Velocity/damping gain. May be 0, must not be negative.
float32 kd

# Whether to request enabling this joint. Whether enabling is actually allowed is still subject to command_router/control/driver safety checks.
bool enable
