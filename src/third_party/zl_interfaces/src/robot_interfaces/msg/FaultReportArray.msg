# Complete snapshot of the currently active faults of a single fault-reporting node.

std_msgs/Header header

# Full ROS name of the reporting node, used to distinguish different node instances.
string reporter_id

# Currently active faults; an empty array means the node has no active faults.
FaultReport[] faults
