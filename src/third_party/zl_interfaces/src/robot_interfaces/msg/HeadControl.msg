# External head control command
# yaw and pitch use angles in degrees, for operator convenience.
# The node converts them to radians internally before sending.

# Target angle (degrees, -180 ~ 180)
float32 yaw
float32 pitch

# true = relative angle (current position + delta), false = absolute angle
bool is_relative
