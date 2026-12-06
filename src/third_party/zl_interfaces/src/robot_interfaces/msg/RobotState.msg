# Robot system state.
# robot_state is the single authority on system state and publishes this message for other modules' admission checks.

# Node starting; parameters and interfaces not fully initialized yet.
uint8 STATE_BOOTING=0
# Initialization phase: loading configuration, models or driver state.
uint8 STATE_INIT=1
# Idle state; no motion commands are output.
uint8 STATE_IDLE=2
# Preparing: running the one-shot stand-up/prepare interpolation; enters READY when done.
uint8 STATE_DO_READY=3
# Ready; high-level control intents can be accepted.
uint8 STATE_READY=4
# RL model prepared but not outputting control yet.
uint8 STATE_RL_STANDBY=5
# RL control running.
uint8 STATE_RL_ACTIVE=6
# Rule controller prepared but not outputting control yet.
uint8 STATE_RULE_STANDBY=7
# Rule control running.
uint8 STATE_RULE_ACTIVE=8
# Transitioning between modes, actions or control sources.
uint8 STATE_TRANSITIONING=9
# Fault state; waiting for acknowledgement or recovery procedure.
uint8 STATE_FAULT=10
# Damping state; controlled damping commands may be published, but model inference is not entered.
uint8 STATE_DAMP=11
# Shutdown or power-off procedure.
uint8 STATE_SHUTDOWN=12

# Standard header; stamp is the status generation time.
std_msgs/Header header

# Current system state, one of the STATE_* constants.
uint8 state
# Current state name, for logs and external API display.
string state_name
# Current active mode, e.g. idle, rl, rule.
string active_mode
# Source currently holding control, e.g. teleop, api, rl_manager.
string active_control_source
# Name of the current active RL model; may be empty in non-RL modes.
string active_rl_model

# Whether the system is currently in a fault state.
bool fault_active
# Current main fault reason; may be empty when there is no fault.
string fault_reason
