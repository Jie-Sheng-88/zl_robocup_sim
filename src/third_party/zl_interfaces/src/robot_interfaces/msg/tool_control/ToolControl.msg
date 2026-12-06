# Control target for one dexterous hand.

# Tool name; the current driver supports Left and Right.
string name
# Target pressure/current of the six finger actuators; the unified range is defined by the underlying SDK.
int16[] tar_force
# Target position of the six finger actuators, unified range 0~1000.
uint16[] tar_pos
# Motion time of the six finger actuators, in ms.
uint16[] tar_duration
