# Dexterous hand state frame.

# Standard header; stamp is the state collection time.
std_msgs/Header header
# End-to-end trace ID of the corresponding control command.
uint64 trace_id
# States of the left and right dexterous hands.
ToolState[] states
