# List of RL model capabilities available on the current runtime platform.
# Published by robot_rl_manager on startup completion and whenever the list changes.

# Standard header; stamp is the list generation time.
std_msgs/Header header

# System architecture the node actually uses for artifact selection, e.g. x86_64, aarch64.
string runtime_platform
# Default model name requested to be loaded at startup.
string default_model_name
# Models actually registered successfully on the current platform.
RlModelInfo[] models
