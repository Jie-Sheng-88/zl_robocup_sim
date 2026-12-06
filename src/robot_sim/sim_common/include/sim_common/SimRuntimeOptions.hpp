#pragma once

#include <rclcpp/rclcpp.hpp>

#include "mj_sim/MujocoSimBase.h"
#include "sim_common/SimErrorModel.hpp"

namespace sim_common {

// Reads two groups of "runtime options" from ROS parameters, shared by SimNodeBase (single robot) and SimZ01StdRobocup (multi-robot):
// parameter names and defaults are defined only once here, so the two nodes don't each write their own set of YAML keys and drift apart.
//
// Parameters are grouped by scope of effect (nested sections in the YAML):
//   viewer.*   —— only affects the window and UI display; does not affect physics stepping or any topic;
//   dynamics.* —— only affects the physics thread's stepping pace and run state; does not change the model itself;
//   errors.*   —— only affects sensor readings and actuation timing; does not change the model's physical parameters.
// Items not present in the YAML keep the struct defaults (= the behavior of Simulate before the change).
SimViewerOptions DeclareViewerOptions(rclcpp::Node* node);
SimDynamicsOptions DeclareDynamicsOptions(rclcpp::Node* node);
SimErrorOptions DeclareErrorOptions(rclcpp::Node* node);

}  // namespace sim_common
