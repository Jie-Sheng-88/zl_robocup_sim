#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <boost/lockfree/spsc_queue.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/driver_status.hpp>
#include <robot_interfaces/msg/joint_commands.hpp>
#include <robot_interfaces/msg/joint_states.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <yesense_interface/msg/nav_all.hpp>
#include <yesense_interface/msg/nav_all_stamped.hpp>

#include "sim_common/SimErrorModel.hpp"
#include "sim_common/SimJointCommand.hpp"

namespace sim_common {

// Zero-state placeholder joint with a fixed name in the JointStates message (no corresponding actuator in the model).
struct PlaceholderJointState {
  std::size_t msg_index{0};  // index in joint_states_msg_.states
  std::string joint_name;    // e.g. "waist_pitch"
};

// Maps n sim joints (in control-name order) to indices of the externally published JointStates message.
struct JointStatesLayout {
  // Length = number of sim joints n; -1 means the joint is not published.
  std::vector<int> sim_to_msg_index;
  // Placeholder entries with fixed names, publishing zero data + JOINT_ERR_NONE.
  std::vector<PlaceholderJointState> placeholders;
};

// A group of "unmodeled joints" (present on the real robot, but with no corresponding actuator in the MuJoCo model):
// published as zero-state placeholders, inserted before the anchor joint.
struct PlaceholderGroup {
  std::string before;                    // anchor: inserted before this sim joint; empty = inserted at the very front
  std::vector<std::string> joint_names;  // unmodeled joint names, in real-robot order
};

// A group of placeholder joints inserted before a given sim joint.
inline PlaceholderGroup PlaceholdersBefore(std::string anchor,
                                           std::vector<std::string> joint_names) {
  return PlaceholderGroup{std::move(anchor), std::move(joint_names)};
}

// A group of placeholder joints inserted at the very front of the publish order (used when the real robot starts with the head joints).
inline PlaceholderGroup PlaceholdersFirst(std::vector<std::string> joint_names) {
  return PlaceholderGroup{"", std::move(joint_names)};
}

// Derives the publish layout from "sim joint list + placeholder groups", avoiding hand-written index offsets:
// publish order = sim joints in control-name order, with the corresponding placeholder joints inserted before each anchor.
// For example:
//   BuildJointStatesLayout(names, {PlaceholdersFirst({"head_yaw", "head_pitch"})})
//   → [head_yaw, head_pitch, names[0], names[1], ...]
//
// Without placeholder groups the result is the identity mapping (quadruped package: published joints map one-to-one to sim joints).
// Throws std::invalid_argument when an anchor is not among the sim joints (a configuration error, exposed early).
JointStatesLayout BuildJointStatesLayout(
    const std::vector<std::string>& simulated_joint_names,
    const std::vector<PlaceholderGroup>& placeholder_groups = {});

struct SimRosNodeOptions {
  std::string node_name;                 // rclcpp node name
  std::string topic_prefix{"/robot"};    // topic prefix (no trailing '/'); multi-robot simulation uses "/robot_0X"
  std::vector<std::string> control_joint_names;  // unified control-system joint_name, in sim joint order
  JointStatesLayout joint_states_layout;
  std::string driver_status_message;     // e.g. "mujoco simulation online (parallel leg)"
  // frame_id of the camera messages (distinguished per robot in multi-robot simulation, to avoid name clashes in TF)
  std::string camera_frame_id{"depth_cam_optical_frame"};
  // true: state.enabled = enable_control_ && cmd.enable (quadruped package semantics)
  // false: state.enabled = cmd.enable (humanoid package semantics)
  bool joint_enabled_requires_enable_control{false};
  // robocup_sim multi-robot patch: false means the robot is not on the field; the node is kept but stops the periodic DriverStatus
  // publishing (joint/IMU/camera are skipped by the physics layer).
  bool active{true};
};

// SimRosNodeBase is only responsible for the ROS 2 communication layer:
// 1. receives /robot/control/hardware_commands;
// 2. publishes /robot/driver/joint_states;
// 3. publishes /robot/driver/status (5 Hz timer);
// 4. converts unified JointCommands into the sim's internal cache by joint_name.
//
// Note: this class does not access real hardware directly and makes no upper-level control decisions. Final position/velocity/
// torque limiting still belongs to robot_control; the sim side only converts to MuJoCo actuator input.
class SimRosNodeBase : public rclcpp::Node {
 public:
  SimRosNodeBase(const SimRosNodeOptions& opts,
                 const rclcpp::NodeOptions& node_options = rclcpp::NodeOptions());
  ~SimRosNodeBase() override = default;

  // Error injection model: injected by the physics layer after the model is loaded (same style as MjInterface::SetErrorModel).
  // The communication layer needs it to apply the errors.command_delay_ms command delay -- UpdateCommandCache is
  // the only command write point shared by all sim packages, so putting it there covers all packages in one place.
  // Public because the multi-robot path calls it on ros_ from outside (RobotChannel is not derived from this class).
  void SetErrorModel(SimErrorModel* model) { error_model_ = model; }

 protected:
  void PublishJointStates();
  void PublishDriverStatus();
  // Take the "latest frame" from the command queue: drain the whole queue and return the last frame enqueued.
  // The command publish rate may be higher than the sim's consumption rate, and frame-by-frame FIFO consumption would make the sim execute stale targets;
  // each step takes only the latest frame and drops the intermediate ones, so the cache always holds the latest control intent.
  bool TryTakeLatestCommand(robot_interfaces::msg::JointCommands& out);
  // Single-frame FIFO dequeue, for controllers that need to consume every frame (quadruped sim path).
  bool PopCommand(robot_interfaces::msg::JointCommands& out);
  // Merge one JointCommands frame into the "latest command" cache, and write the frame from errors.command_delay_ms ago
  // into sim_joint_commands_ (read by ComputeControl). Unknown joints are ignored.
  // time is the sim time (d->time): the delay line is indexed by it, decoupled from the physics step.
  void UpdateCommandCache(const robot_interfaces::msg::JointCommands& msg, double time);
  int GetSimJointIndex(const std::string& joint_name) const;
  const std::vector<std::string>& GetSimJointNames() const { return sim_joint_names_; }

  // enable_control_ indicates whether the sim actuators accept control input. Even when true, it only writes
  // MuJoCo's d->ctrl and never triggers real hardware communication.
  bool enable_control_{true};
  // robocup_sim multi-robot patch: robots not on the field don't create the DriverStatus timer.
  bool active_{true};
  // Tunable parameters (from each sim package's own config YAML):
  // driver_status_period_ms_ — periodic DriverStatus publish period;
  // camera_period_us_ — depth camera publish period; 0 means no camera topics are created or published.
  std::int64_t driver_status_period_ms_{200};
  std::int64_t camera_period_us_{0};
  // The order of sim_joint_commands_ strictly corresponds to the sim joints (consistent with control_joint_names).
  // It is the **delayed** reference (ComputeControl reads this); sim_joint_commands_fresh_ holds the undelayed
  // latest reference, used by the merge logic that "keeps other joints' previous values when a frame only contains some joints" --
  // merging directly into the delayed cache would lose the new values of the intermediate frames.
  std::vector<SimJointCommand> sim_joint_commands_;
  std::vector<SimJointCommand> sim_joint_commands_fresh_;
  SimErrorModel* error_model_{nullptr};
  robot_interfaces::msg::JointStates joint_states_msg_;
  robot_interfaces::msg::DriverStatus driver_status_msg_;
  JointStatesLayout joint_states_layout_;
  bool joint_enabled_requires_enable_control_{false};
  // Topic prefix (validated at construction: starts with '/', does not end with '/') and camera frame_id.
  std::string topic_prefix_;
  std::string camera_frame_id_;

  // The ROS subscription callback and the MuJoCo control callback run on different threads.
  // A single-producer single-consumer queue safely passes ROS commands to the sim control loop.
  boost::lockfree::spsc_queue<robot_interfaces::msg::JointCommands,
                              boost::lockfree::capacity<10>> cmd_queue_;

  // ---- Physical-quantity topics: the publish action and message objects belong to the communication layer; values are injected by the physics layer (SimNodeBase).
  // imu_data_ fields are filled in by the physics layer, then PublishImu sends it;
  // camera topics are serialized and published by PublishImages after the physics layer passes in the render results.
  yesense_interface::msg::NavAll imu_data_;
  // Companion topic imu/nav_all_stamped: the same frame of data with a ROS publish timestamp attached.
  yesense_interface::msg::NavAllStamped imu_stamped_data_;
  void PublishImu();
  // stamp_sec = time of the frame content (scene snapshot) (system clock seconds); falls back to the publish time when <= 0.
  void PublishImages(const std::vector<unsigned char>& rgb, const std::vector<float>& depth,
                     int width, int height, double stamp_sec = 0.0);
  sensor_msgs::msg::CameraInfo camera_info_msg_;
  bool camera_info_ready_{false};

 private:
  void LoadParam();
  void InitCommandCache();
  void InitRosInterfaces();
  void HandleHardwareCommands(const robot_interfaces::msg::JointCommands& msg);

  // sim_joint_names_ uses the unified control-system joint_name, not the internal names in the MuJoCo XML.
  // This way robot_control/robot_rl_manager still only have to deal with the unified robot_interfaces interface.
  std::vector<std::string> sim_joint_names_;
  std::string driver_status_message_;
  rclcpp::Subscription<robot_interfaces::msg::JointCommands>::SharedPtr sub_hardware_commands_;
  rclcpp::Publisher<robot_interfaces::msg::JointStates>::SharedPtr pub_joint_states_;
  rclcpp::Publisher<robot_interfaces::msg::DriverStatus>::SharedPtr pub_driver_status_;
  rclcpp::Publisher<yesense_interface::msg::NavAll>::SharedPtr imu_pub_;
  rclcpp::Publisher<yesense_interface::msg::NavAllStamped>::SharedPtr imu_stamped_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr color_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_;
  rclcpp::TimerBase::SharedPtr driver_status_timer_;
  uint32_t joint_state_sequence_{0};
  uint64_t last_command_trace_id_{0};
  uint32_t last_command_sequence_{0};
};

}  // namespace sim_common
