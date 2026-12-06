# State of one dexterous hand.

# Tool name.
string name
# Enable state: 0 = not enabled, 1 = enabled.
int32 enable_state
# State or error description.
string description
# Current finger pressure, in g; non-tactile versions may only provide placeholder data.
float32[] current_force
# Current position of the six finger actuators.
uint16[] actpos
