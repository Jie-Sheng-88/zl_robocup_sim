#pragma once

// RobotRosChannel is the ROS channel of "one robot" in the multi-robot simulation (sim_z01_std_robocup):
// each instance is an rclcpp::Node (topic prefix given by SimRosNodeOptions::topic_prefix),
// exposing SimRosNodeBase's protected capabilities through an explicit interface to the physics layer, which does not inherit from Node.
//
// Threading convention:
//   - ConsumeLatestCommand / PublishJointStateFrame / PublishImuFrame /
//     PublishCameraFrame / UpdateCameraInfo may only be called from the physics thread;
//   - subscription callbacks and the DriverStatus timer are driven by the executor thread; they only enqueue (spsc_queue).
//
// Joint state filling reuses the free functions of sim_common/SimStateFill.hpp, sharing the same semantics with the single-robot simulation
// (SimNodeBase).

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/joint_commands.hpp>

#include "sim_common/SimRosNodeBase.hpp"
#include "sim_common/SimStateFill.hpp"

namespace sim_common {

class RobotRosChannel : public SimRosNodeBase {
 public:
  RobotRosChannel(const SimRosNodeOptions& opts,
                  const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions())
      : SimRosNodeBase(opts, node_options) {}

  // Physics thread: drain the command queue and keep only the latest frame (for cache semantics see TryTakeLatestCommand).
  // time is the sim time (d->time), used to index the errors.command_delay_ms delay line.
  void ConsumeLatestCommand(double time) {
    robot_interfaces::msg::JointCommands msg;
    if (TryTakeLatestCommand(msg)) {
      UpdateCommandCache(msg, time);
    }
  }

  // Physics thread: write and publish one JointStates frame (q/dq/tau must be filled in before calling).
  void PublishJointStateFrame(const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
                              const Eigen::VectorXd& tau) {
    FillJointStatesMessage(sim_joint_commands_, joint_states_layout_,
                           joint_enabled_requires_enable_control_, enable_control_, q, dq, tau,
                           joint_states_msg_);
    PublishJointStates();
  }

  // Physics thread: write and publish one IMU (NavAll) frame.
  void PublishImuFrame(const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
                       const Eigen::Vector3d& acc) {
    FillImuMessage(q, dq, acc, imu_data_);
    PublishImu();
  }

  // Physics thread: prepare CameraInfo from the model camera parameters (only needs to be called once after model load).
  void UpdateCameraInfo(const mjModel& model, int cam_id) {
    FillCameraInfoMessage(model, cam_id, camera_frame_id_, camera_info_msg_);
    camera_info_ready_ = true;
  }

  // Physics thread: publish one depth/RGB image frame (including camera_info).
  // stamp_sec = frame content time (system clock seconds); the publish time is used when <= 0.
  void PublishCameraFrame(const std::vector<unsigned char>& rgb,
                          const std::vector<float>& depth, int width, int height,
                          double stamp_sec = 0.0) {
    PublishImages(rgb, depth, width, height, stamp_sec);
  }

  // Physics thread: reset the command cache to its initial state (position/velocity/effort/kp/kd = 0,
  // enable = false), i.e. "joint torques return to their initial settings". Used for /reload_*.
  void ClearCommands() {
    for (auto& command : sim_joint_commands_) {
      command = SimJointCommand{};
    }
  }

  const std::vector<SimJointCommand>& commands() const { return sim_joint_commands_; }
  bool enable_control() const { return enable_control_; }
  std::int64_t camera_period_us() const { return camera_period_us_; }
  void set_camera_period_us(std::int64_t period_us) { camera_period_us_ = period_us; }
  const std::string& camera_frame_id() const { return camera_frame_id_; }
};

}  // namespace sim_common
