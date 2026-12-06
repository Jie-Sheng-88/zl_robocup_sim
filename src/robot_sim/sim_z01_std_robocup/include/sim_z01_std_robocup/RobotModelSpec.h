#ifndef SIMZ01STDROBOCUP_ROBOTMODELSPEC_H
#define SIMZ01STDROBOCUP_ROBOTMODELSPEC_H

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "mj_sim/MotorSpec.h"
#include "sim_common/SimRosNodeBase.hpp"

// RobotModelSpec is the single source of the naming and joint/motor tables of "one robot in the multi-robot model".
//
// Why build names in C++ instead of using the generated robot_header/Z01_std_robocup.h:
// header_generator.py only takes the first <actuator>/<sensor> block and the first body with a free joint;
// of the 174 names only robot_01's 29 are in the "first block", so the other robots can't get theirs;
// and the 6 robots differ in the XML only by a uniform prefix, so
// concatenating "robot_0X_" + the Z01_std_parallel_ankle template name is the most robust.
//
// External (ROS-side) joint names carry no prefix, exactly the same as sim_z01_std_football_player;
// robot_control/robot_rl_manager only need to distinguish robots by topic prefix, without knowing the prefix naming rule.
namespace sim_z01_std_robocup {

struct RobotModelSpec {
  // Matches the actual count in the MuJoCo model (Z01_std_parallel_ankle's 29 actuators).
  static constexpr int kRobotCount = 6;
  static constexpr int kJointCount = 29;

  int index{0};            // 0..5 -> robot_01..robot_06
  std::string mj_prefix;   // MuJoCo object prefix, e.g. "robot_01_"
  std::string ros_prefix;  // ROS topic prefix, e.g. "/robot_01"

  std::vector<std::string> mj_joint_names;       // robot_01_left_hip_pitch ...
  std::vector<std::string> mj_actuator_names;    // robot_01_left_hip_pitch_motor ...
  std::string mj_base_name;                      // robot_01_torso_link
  std::string mj_orientation_sensor;             // robot_01_base_rotation
  std::string mj_gyro_sensor;                    // robot_01_base_ang_vel
  std::string mj_acc_sensor;                     // robot_01_base_acc
  std::string mj_camera_name;                    // robot_01_depth_cam

  // ROS node name: sim_z01_std_robocup_robot_01 ...
  std::string RosNodeName() const;
  // Team: 1 = robot_01~03 (outside the y=+4.5 sideline, defending the x=+7.02 goal); 2 = robot_04~06.
  int team() const { return index < kRobotCount / 2 ? 1 : 2; }
};

// Throws std::out_of_range when index is out of range.
RobotModelSpec MakeRobotModelSpec(int index);

// Unified control-system joint names (no prefix, order strictly aligned with kJointsName on the MuJoCo side:
// left_ankle_pitch/left_ankle_roll correspond to left_ankle_1/left_ankle_2 in the model).
const std::vector<std::string>& ControlJointNames();

// Published JointStates layout: 29 sim joints + two placeholders waist_pitch/waist_roll
// (this model's waist only has the waist_yaw actuator), consistent with football_player's 31-entry view.
const sim_common::JointStatesLayout& PublishedJointStatesLayout();

// Motor table, in control joint order (same as sim_z01_std_football_player).
const std::array<motor_spec::MotorSpec, RobotModelSpec::kJointCount>& MotorSpecs();

// Startup self-check: throws when RobotModelSpec's joint count doesn't match the generated robot_header,
// so that "misspelled names" don't turn into silent failures at runtime.
void ValidateAgainstGeneratedHeader();

}  // namespace sim_z01_std_robocup

#endif  // SIMZ01STDROBOCUP_ROBOTMODELSPEC_H
