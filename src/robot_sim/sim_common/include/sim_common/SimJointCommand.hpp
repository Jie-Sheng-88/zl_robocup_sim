#pragma once

// Single-joint command cache used inside the simulation.
//
// It was pulled out of SimRosNodeBase.hpp into its own file so that SimErrorModel can also use it for the "command delay":
// SimErrorModel must stay ROS-independent (depends only on Eigen + mujoco), while SimRosNodeBase.hpp
// drags in rclcpp/message types. This struct is plain POD with no ROS types, so both sides can include it.
//
// robot_control outputs robot_interfaces/msg/JointCommand; only the fields the MuJoCo controller
// really needs are kept here, to avoid parsing whole ROS messages frequently in the control loop.

namespace sim_common {

struct SimJointCommand {
  double position{0.0};
  double velocity{0.0};
  double effort{0.0};
  double kp{0.0};
  double kd{0.0};
  bool enable{false};
};

}  // namespace sim_common
