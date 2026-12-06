# Unified high-level control intent.
# teleop, HTTP/API, SDK, MQTT, cloud or tool entry points must first convert to this message,
# and must not bypass command_router to send joint commands directly.

# Standard header; stamp is used to decide whether the intent has expired.
std_msgs/Header header

# Intent source, e.g. teleop, http, mqtt, sdk, cloud, test.
string source
# Intent type: status, motion, mode, model, config or reset.
string intent_type
# Specific command, e.g. ready, walk, switch_mode, switch_model, speed.
string command
# Command target or argument. mode uses rl/rule; model uses the model name; config uses the config value.
string action

# Desired forward velocity, in m/s.
float32 linear_x_mps
# Desired lateral velocity, in m/s.
float32 linear_y_mps
# Desired yaw rate, in rad/s.
float32 angular_z_radps

# Intent priority.
uint8 priority
