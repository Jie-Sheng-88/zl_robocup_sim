#include "sim_common/SimRosNodeBase.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <functional>
#include <stdexcept>

#include <rclcpp/qos.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace sim_common {

JointStatesLayout BuildJointStatesLayout(
    const std::vector<std::string>& simulated_joint_names,
    const std::vector<PlaceholderGroup>& placeholder_groups) {
  // The anchor must be one of the sim joints (an empty anchor means "insert at the very front").
  for (const auto& group : placeholder_groups) {
    if (group.before.empty()) {
      continue;
    }
    if (std::find(simulated_joint_names.begin(), simulated_joint_names.end(),
                  group.before) == simulated_joint_names.end()) {
      throw std::invalid_argument(
          "JointStates 布局锚点不是仿真关节: " + group.before);
    }
  }

  JointStatesLayout layout;
  layout.sim_to_msg_index.assign(simulated_joint_names.size(), -1);

  std::size_t next_index = 0;
  const auto emit_group = [&layout, &next_index](const PlaceholderGroup& group) {
    for (const auto& name : group.joint_names) {
      layout.placeholders.push_back(PlaceholderJointState{next_index++, name});
    }
  };

  // 1) Leading placeholder group (used when the real robot starts with the head joints)
  for (const auto& group : placeholder_groups) {
    if (group.before.empty()) {
      emit_group(group);
    }
  }
  // 2) Sim joints, with their placeholder groups inserted before each anchor
  for (std::size_t i = 0; i < simulated_joint_names.size(); ++i) {
    for (const auto& group : placeholder_groups) {
      if (group.before == simulated_joint_names[i]) {
        emit_group(group);
      }
    }
    layout.sim_to_msg_index[i] = static_cast<int>(next_index++);
  }
  return layout;
}

SimRosNodeBase::SimRosNodeBase(const SimRosNodeOptions& opts,
                               const rclcpp::NodeOptions& node_options)
    : rclcpp::Node(opts.node_name, node_options),
      active_(opts.active),
      sim_joint_commands_(opts.control_joint_names.size()),
      sim_joint_commands_fresh_(opts.control_joint_names.size()),
      joint_states_layout_(opts.joint_states_layout),
      joint_enabled_requires_enable_control_(opts.joint_enabled_requires_enable_control),
      topic_prefix_(opts.topic_prefix),
      camera_frame_id_(opts.camera_frame_id),
      sim_joint_names_(opts.control_joint_names),
      driver_status_message_(opts.driver_status_message) {
  // The topic prefix must look like "/robot": with a leading '/' and no trailing '/', otherwise the assembled topic names
  // would contain double slashes or be relative names; the node would start but the topic tree would be silently misplaced.
  if (topic_prefix_.empty() || topic_prefix_.front() != '/' || topic_prefix_.back() == '/') {
    throw std::invalid_argument("SimRosNodeOptions::topic_prefix 非法: " + topic_prefix_);
  }
  LoadParam();
  InitCommandCache();
  InitRosInterfaces();
}

void SimRosNodeBase::LoadParam() {
  // enable_control only controls whether commands are written into MuJoCo's d->ctrl.
  // It is not a hardware enable switch and never accesses real hardware such as EtherCAT/CAN/serial.
  // The sim environment allows control input by default; to only observe the model, override it to false in launch/CLI.
  this->declare_parameter<bool>("enable_control", true);
  enable_control_ = this->get_parameter("enable_control").as_bool();
  // Tunable constants such as publish rates: defaults are only a fallback; actual values come from each sim package's config YAML.
  this->declare_parameter<int64_t>("driver_status_period_ms", 200);
  driver_status_period_ms_ = this->get_parameter("driver_status_period_ms").as_int();
  this->declare_parameter<int64_t>("camera_period_us", 0);
  camera_period_us_ = this->get_parameter("camera_period_us").as_int();
  RCLCPP_INFO(this->get_logger(), "Enable control: %d", enable_control_);
  RCLCPP_INFO(this->get_logger(), "MuJoCo joint count: %d",
              static_cast<int>(sim_joint_names_.size()));
}

void SimRosNodeBase::InitCommandCache() {
  // At startup all sim joints are disabled by default, to avoid writing non-zero targets to MuJoCo actuators right after the node starts.
  for (auto& command : sim_joint_commands_fresh_) {
    command = SimJointCommand{};
  }
  sim_joint_commands_ = sim_joint_commands_fresh_;
  for (auto& command : sim_joint_commands_) {
    command.position = 0.0;
    command.velocity = 0.0;
    command.effort = 0.0;
    command.kp = 0.0;
    command.kd = 0.0;
    command.enable = false;
  }

  // The size of the published JointStates message is determined by the layout:
  // 31 for the humanoid package (29 sim joints + 2 placeholders), 12 for the quadruped package.
  std::size_t total_states = 0;
  for (const int msg_index : joint_states_layout_.sim_to_msg_index) {
    if (msg_index >= 0) {
      total_states = std::max(total_states, static_cast<std::size_t>(msg_index) + 1);
    }
  }
  for (const auto& placeholder : joint_states_layout_.placeholders) {
    total_states = std::max(total_states, placeholder.msg_index + 1);
  }
  joint_states_msg_.states.resize(total_states);

  for (std::size_t i = 0; i < sim_joint_names_.size(); ++i) {
    const int msg_index = joint_states_layout_.sim_to_msg_index[i];
    if (msg_index < 0) {
      continue;
    }
    joint_states_msg_.states[static_cast<std::size_t>(msg_index)].joint_name =
        sim_joint_names_[i];
  }
  for (const auto& placeholder : joint_states_layout_.placeholders) {
    joint_states_msg_.states[placeholder.msg_index].joint_name = placeholder.joint_name;
  }

  // The sim driver is online with no fault by default. state_manager relies on DriverStatus to decide whether the system can enter READY.
  driver_status_msg_.status = robot_interfaces::msg::DriverStatus::STATUS_ONLINE;
  driver_status_msg_.status_message = driver_status_message_;
  driver_status_msg_.fault_active = false;
  driver_status_msg_.online = true;
  driver_status_msg_.total_joints = static_cast<uint32_t>(total_states);
}

void SimRosNodeBase::InitRosInterfaces() {
  auto qos = rclcpp::SensorDataQoS();

  sub_hardware_commands_ = this->create_subscription<robot_interfaces::msg::JointCommands>(
      topic_prefix_ + "/control/hardware_commands", qos,
      std::bind(&SimRosNodeBase::HandleHardwareCommands, this, std::placeholders::_1));
  pub_joint_states_ = this->create_publisher<robot_interfaces::msg::JointStates>(
      topic_prefix_ + "/driver/joint_states", qos);
  pub_driver_status_ = this->create_publisher<robot_interfaces::msg::DriverStatus>(
      topic_prefix_ + "/driver/status", 10);
  // robocup_sim multi-robot patch: robots not on the field get no timer, avoiding meaningless status published at 5 Hz.
  if (active_) {
    driver_status_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(driver_status_period_ms_),
        std::bind(&SimRosNodeBase::PublishDriverStatus, this));
  }

  // Publish a NavAll compatible with the real yesense driver, so robot_rl_manager can reuse the same IMU input handling
  // logic on both the sim and real-robot paths.
  imu_pub_ = this->create_publisher<yesense_interface::msg::NavAll>(
      topic_prefix_ + "/imu/nav_all", 10);
  // Companion topic: NavAll itself has no header; the timestamp is provided by the topic with a Header.
  imu_stamped_pub_ = this->create_publisher<yesense_interface::msg::NavAllStamped>(
      topic_prefix_ + "/imu/nav_all_stamped", 10);

  if (camera_period_us_ > 0) {
    // Create RealSense-style topic publishers
    color_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        topic_prefix_ + "/camera/color/image_raw", 10);
    depth_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        topic_prefix_ + "/camera/depth/image_rect_raw", 10);
    color_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        topic_prefix_ + "/camera/color/camera_info", 10);
    depth_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        topic_prefix_ + "/camera/depth/camera_info", 10);
  }
}

void SimRosNodeBase::HandleHardwareCommands(const robot_interfaces::msg::JointCommands& msg) {
  // The subscription callback only enqueues, without heavy computation, to minimize blocking time in the ROS executor.
  if (cmd_queue_.write_available()) {
    cmd_queue_.push(msg);
  } else {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "sim command queue is full, drop the command");
  }
}

bool SimRosNodeBase::TryTakeLatestCommand(robot_interfaces::msg::JointCommands& out) {
  // Drain the queue and keep the last frame enqueued. Even if the push side occasionally drops frames, the consumer side always
  // gets the latest command and never executes cached targets older than the latest intent.
  bool took_any = false;
  robot_interfaces::msg::JointCommands tmp;
  while (cmd_queue_.pop(tmp)) {
    out = std::move(tmp);
    took_any = true;
  }
  return took_any;
}

bool SimRosNodeBase::PopCommand(robot_interfaces::msg::JointCommands& out) {
  // Single-frame FIFO dequeue. The quadruped sim controller consumes every command frame by frame, keeping the original behavior.
  return cmd_queue_.pop(out);
}

void SimRosNodeBase::UpdateCommandCache(const robot_interfaces::msg::JointCommands& msg,
                                        double time) {
  last_command_trace_id_ = msg.trace_id;
  last_command_sequence_ = msg.sequence;

  // A command frame may not cover the whole body, and may contain joints the current MuJoCo model doesn't have.
  // Here the "latest reference" cache is updated by joint_name; joints not present keep their previous cached value.
  for (const auto& command_msg : msg.commands) {
    const int sim_index = GetSimJointIndex(command_msg.joint_name);
    if (sim_index < 0) {
      // Unknown/unmodeled joints are ignored on the sim driver side. The joint whitelist and rejection logic belong to
      // robot_router/robot_control; no duplicate arbitration on the sim side.
      continue;
    }
    auto& command = sim_joint_commands_fresh_[static_cast<size_t>(sim_index)];
    command.position = static_cast<double>(command_msg.position);
    command.velocity = static_cast<double>(command_msg.velocity);
    command.effort = static_cast<double>(command_msg.effort);
    command.kp = static_cast<double>(command_msg.kp);
    command.kd = static_cast<double>(command_msg.kd);
    command.enable = command_msg.enable;
  }

  // errors.command_delay_ms: delay the whole "latest reference" by Δ in sim time before handing it to ComputeControl.
  // On the real robot the driver receives the target position/velocity/feedforward and gains from Δ ago, but closes PD with **its own encoder**
  // -- so this delay is on the reference path (outside the loop); it only makes tracking lag, unlike torque_delay_ms which
  // directly eats phase margin. This is also the right place for the measured 25~40 ms of "command published -> torque applied".
  if (error_model_ != nullptr) {
    error_model_->ApplyCommandDelay(time, sim_joint_commands_fresh_, sim_joint_commands_);
  } else {
    sim_joint_commands_ = sim_joint_commands_fresh_;
  }
}

int SimRosNodeBase::GetSimJointIndex(const std::string& joint_name) const {
  // The joint count is small, so a linear search is simple and reliable enough; could switch to unordered_map if more models are added later.
  const auto it = std::find(sim_joint_names_.begin(), sim_joint_names_.end(), joint_name);
  if (it == sim_joint_names_.end()) {
    return -1;
  }
  return static_cast<int>(std::distance(sim_joint_names_.begin(), it));
}

void SimRosNodeBase::PublishJointStates() {
  const auto now = this->get_clock()->now();
  joint_states_msg_.header.stamp = now;
  // sequence is maintained by the sim driver, so command_router/state_manager can check whether the state stream keeps updating.
  joint_states_msg_.sequence = ++joint_state_sequence_;
  joint_states_msg_.last_command_trace_id = last_command_trace_id_;
  joint_states_msg_.last_command_sequence = last_command_sequence_;
  pub_joint_states_->publish(joint_states_msg_);
}

void SimRosNodeBase::PublishDriverStatus() {
  // active_joints counts the sim joints with enable=true in the current command cache.
  // This is not the number of online hardware joints; it is only for sim diagnostics and state observation.
  uint32_t active_joints = 0;
  for (const auto& command : sim_joint_commands_) {
    if (command.enable) {
      ++active_joints;
    }
  }

  const auto now = this->get_clock()->now();
  driver_status_msg_.header.stamp = now;
  driver_status_msg_.online = true;
  driver_status_msg_.fault_active = false;
  driver_status_msg_.active_joints = active_joints;
  driver_status_msg_.faulted_joints = 0;
  driver_status_msg_.faulted_joint_names.clear();
  pub_driver_status_->publish(driver_status_msg_);
}

void SimRosNodeBase::PublishImu() {
  // Pure publish action: the physical-quantity fields of imu_data_ are injected by SimNodeBase before publishing.
  imu_pub_->publish(imu_data_);

  // The companion topic is published in the same frame as NavAll; stamp is the publish time; frame_id is left empty by convention.
  imu_stamped_data_.header.stamp = this->get_clock()->now();
  imu_stamped_data_.data = imu_data_;
  imu_stamped_pub_->publish(imu_stamped_data_);
}

namespace
{

// Flip image rows vertically, converting MuJoCo's bottom-up render output to ROS images' top-down row order.
template <typename T>
std::vector<T> FlipVertically(const std::vector<T>& src, int width, int height, int channels) {
  std::vector<T> flipped(src.size());
  const std::size_t row_size = static_cast<std::size_t>(width) * channels;
  for (int y = 0; y < height; ++y) {
    const std::size_t src_row = static_cast<std::size_t>(height - 1 - y) * row_size;
    std::memcpy(&flipped[static_cast<std::size_t>(y) * row_size], &src[src_row],
                row_size * sizeof(T));
  }
  return flipped;
}

}  // namespace

void SimRosNodeBase::PublishImages(const std::vector<unsigned char>& rgb,
                                   const std::vector<float>& depth, int width, int height,
                                   double stamp_sec) {
  // Serialize the raw pixel data output by the render layer into RealSense-style topic messages and publish them.
  // When stamp_sec > 0, stamp with the frame content (scene snapshot) time: images and physical quantities such as head pose are aligned by timestamp
  // (the publish time is later than the render snapshot, which would introduce attitude pairing errors of several degrees while panning the head); <=0 falls back to the publish time.
  rclcpp::Time now =
      stamp_sec > 0.0
          ? rclcpp::Time(static_cast<int64_t>(stamp_sec * 1e9), this->get_clock()->get_clock_type())
          : this->get_clock()->now();

  const auto rgb_flipped = FlipVertically(rgb, width, height, 3);
  const auto depth_flipped = FlipVertically(depth, width, height, 1);

  // ---- Publish the RGB image ----
  auto rgb_msg = std::make_unique<sensor_msgs::msg::Image>();
  rgb_msg->header.stamp = now;
  rgb_msg->header.frame_id = camera_frame_id_;
  rgb_msg->width = width;
  rgb_msg->height = height;
  rgb_msg->encoding = sensor_msgs::image_encodings::RGB8;  // RealSense default RGB8
  rgb_msg->step = width * 3;
  rgb_msg->data = rgb_flipped;  // copy the data directly
  color_image_pub_->publish(std::move(rgb_msg));

  // ---- Publish the depth image ----
  auto depth_msg = std::make_unique<sensor_msgs::msg::Image>();
  depth_msg->header.stamp = now;
  depth_msg->header.frame_id = camera_frame_id_;
  depth_msg->width = width;
  depth_msg->height = height;
  depth_msg->encoding = sensor_msgs::image_encodings::TYPE_32FC1;  // 32-bit float, in meters
  depth_msg->step = width * sizeof(float);
  // Convert the float array to a byte stream
  depth_msg->data.resize(depth_flipped.size() * sizeof(float));
  std::memcpy(depth_msg->data.data(), depth_flipped.data(), depth_msg->data.size());
  depth_image_pub_->publish(std::move(depth_msg));

  // ---- Publish the corresponding camera_info ----
  if (camera_info_ready_) {
    camera_info_msg_.header.stamp = now;
    color_info_pub_->publish(camera_info_msg_);
    depth_info_pub_->publish(camera_info_msg_);
  }
}

}  // namespace sim_common
