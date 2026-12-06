#include "sim_common/SimNodeBase.hpp"

#include <chrono>

#include "sim_common/SimRuntimeOptions.hpp"
#include "sim_common/SimStateFill.hpp"
#include "sim_common/quaternion_utils.hpp"

namespace sim_common {

SimNodeBase::SimNodeBase(const SimNodeOptions& opts, const rclcpp::NodeOptions& node_options)
    : MujocoSimBase(),
      SimRosNodeBase(opts.ros, node_options),
      mj_interface_(opts.mj_config),
      q_rel_(Eigen::VectorXd::Zero(
          static_cast<Eigen::Index>(opts.mj_config.joint_names.size()) + 7)),
      dq_rel_(Eigen::VectorXd::Zero(
          static_cast<Eigen::Index>(opts.mj_config.joint_names.size()) + 6)),
      tau_rel_(Eigen::VectorXd::Zero(
          static_cast<Eigen::Index>(opts.mj_config.joint_names.size()) + 6)),
      q_pub_(Eigen::VectorXd::Zero(
          static_cast<Eigen::Index>(opts.mj_config.joint_names.size()) + 7)),
      dq_pub_(Eigen::VectorXd::Zero(
          static_cast<Eigen::Index>(opts.mj_config.joint_names.size()) + 6)),
      tau_pub_(Eigen::VectorXd::Zero(
          static_cast<Eigen::Index>(opts.mj_config.joint_names.size()) + 6)),
      opts_(opts) {
  RCLCPP_INFO(this->get_logger(), "%s node created!", opts.ros.node_name.c_str());
  // xml_path is pointed by the launch to the MuJoCo XML in the mj_sim package. This way the sim model resources are installed with the package,
  // independent of the source path.
  this->declare_parameter<std::string>("xml_path", "");
  xml_path = this->get_parameter("xml_path").as_string();

  // Publish rates and tunable physical constants: defaults are only a fallback; actual values come from each sim package's config YAML.
  this->declare_parameter<double>("base_z", 1.0);
  base_z_ = this->get_parameter("base_z").as_double();
  this->declare_parameter<double>("camera_distance", 3.0);
  camera_distance_ = this->get_parameter("camera_distance").as_double();
  this->declare_parameter<double>("camera_azimuth", 145.0);
  camera_azimuth_ = this->get_parameter("camera_azimuth").as_double();
  this->declare_parameter<double>("camera_elevation", -20.0);
  camera_elevation_ = this->get_parameter("camera_elevation").as_double();
  // Initial window camera: 0 = free, 1 = track the base (default, same as before the change),
  // >=2 = the (camera_index - 2)-th fixed camera in the model (i.e. the ones switched to with the [ / ] keys in the window).
  this->declare_parameter<int>("camera_index", 1);
  camera_index_ = this->get_parameter("camera_index").as_int();
  this->declare_parameter<int64_t>("state_publish_period_us", 5000);
  state_publish_period_us_ = this->get_parameter("state_publish_period_us").as_int();

  // Grouped window/physics-pace parameters: viewer.* only affects the UI display, dynamics.* only affects the physics stepping pace.
  // Parameter names and defaults are defined in SimRuntimeOptions.hpp; this only reads them.
  // viewer.gpu_offload must be applied before GLFW/GLX initialization; the other viewer/dynamics items
  // are written by MujocoSimBase::ApplyStartupOptions() after Simulate is created.
  viewer_options_ = sim_common::DeclareViewerOptions(this);
  // In headless mode no GLFW window is created, so skip the PRIME offload environment variables and logs.
  if (!MujocoSimBase::DetectHeadlessMode()) {
    ::ApplyGpuOffloadEnvironment(viewer_options_);
  }
  dynamics_options_ = sim_common::DeclareDynamicsOptions(this);

  // Error injection (sensor errors + actuation delay). The actual sampling is done in InitInterface() -- only there
  // are the joint/actuator tables and timestep known after model load.
  error_options_ = sim_common::DeclareErrorOptions(this);

  if (enable_control_) {
    RCLCPP_INFO(this->get_logger(), "MuJoCo simulation control input is enabled.");
  }

  // The launch file passes record_folder; CSV recording has been removed; only the parameter declaration is kept to avoid warnings.
  this->declare_parameter<std::string>("record_folder", "");
}

SimNodeBase::~SimNodeBase() {
  ros_spin_running_ = false;
  executor_.cancel();
  if (ros_spin_thread_.joinable()) {
    ros_spin_thread_.join();
  }
}

void SimNodeBase::Start() {
  // MuJoCo Run() occupies the main thread, so ROS subscriptions and timers need a separate executor thread.
  // Start() is called after std::make_shared, when enable_shared_from_this is ready.
  reset_service_ = this->create_service<std_srvs::srv::Trigger>(
      topic_prefix_ + "/sim/reset",
      [this](
          const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
          std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        // Only set an atomic flag; the actual reset runs on the physics thread.
        RequestReset();
        response->success = true;
        response->message = "sim reset requested";
      });
  // Winding down the thread needs the node itself for remove_node, but the join happens inside the destructor -- by then
  // the strong count is already zero, and calling shared_from_this() would throw std::bad_weak_ptr and
  // std::terminate (observed: process exit code -6). So store a weak reference here and lock() it when winding down.
  weak_self_ = shared_from_this();
  ros_spin_running_ = true;
  ros_spin_thread_ = std::thread(&SimNodeBase::RunRosExecutor, this);
}

void SimNodeBase::RunRosExecutor() {
  {
    auto self = weak_self_.lock();
    if (!self) {
      return;
    }
    executor_.add_node(self);
  }
  while (ros_spin_running_ && rclcpp::ok()) {
    executor_.spin_once(std::chrono::milliseconds(1));
  }
  // After ROS 2 receives SIGINT/SIGTERM, notify the MuJoCo GUI/physics loop to exit synchronously,
  // otherwise RenderLoop keeps blocking and launch can only SIGKILL the sim process in the end.
  if (sim_ != nullptr) {
    sim_->exitrequest.store(1);
  }
  // If destruction has started (or even finished), lock() returns empty; just skip;
  // never use shared_from_this() here, otherwise bad_weak_ptr is certain to be thrown.
  if (auto self = weak_self_.lock()) {
    executor_.remove_node(self);
  }
}

void SimNodeBase::InitRobotState(mjData* d) {
  if (m_ == nullptr || d == nullptr) {
    return;
  }

  // Initial floating-base position: z is configured by base_z in the config YAML, so the robot starts landing/standing from the given height.
  d->qpos[0] = 0.0;
  d->qpos[1] = 0.0;
  d->qpos[2] = base_z_;
  d->qpos[3] = 1.0;
  d->qpos[4] = 0.0;
  d->qpos[5] = 0.0;
  d->qpos[6] = 0.0;

  if (opts_.initial_joint_positions.empty()) {
    // Humanoid path: no extra joint angles are set; all MuJoCo joints start at 0.
    const std::size_t n = mj_interface_.GetJointCount();
    for (std::size_t i = 7; i < n + 7; ++i) {
      d->qpos[i] = 0.0;
    }
  } else {
    // Quadruped path: set the initial pose by joint name and zero the velocities.
    const auto& joint_names = opts_.mj_config.joint_names;
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
      const int joint_id = mj_name2id(m_, mjOBJ_JOINT, joint_names[i].c_str());
      if (joint_id < 0) {
        RCLCPP_ERROR(get_logger(), "Initial-state joint not found: %s", joint_names[i].c_str());
        continue;
      }
      d->qpos[m_->jnt_qposadr[joint_id]] = opts_.initial_joint_positions[i];
      d->qvel[m_->jnt_dofadr[joint_id]] = 0.0;
    }
  }
}

void SimNodeBase::InitInterface() {
  // After the MuJoCo model is loaded, build the mapping from joint/actuator/sensor names to internal indices.
  mj_interface_.LoadMjModel(m_);
  interface_ready_ = mj_interface_.InitDataHandle();
  if (!interface_ready_) {
    RCLCPP_ERROR(get_logger(), "Failed to initialize MuJoCo object mappings for %s",
                 get_name());
    return;
  }

  // Error injection: after model load, draw the constant errors once by errors.seed. GUI Reload goes through here again,
  // and the same seed draws the same "individual" (zero offsets etc. stay unchanged).
  error_model_.Configure(error_options_);
  if (error_model_.enabled()) {
    error_model_.Init(mj_interface_.GetJointCount(), mj_interface_.GetMotorIds(), m_->opt.timestep);
    mj_interface_.SetErrorModel(&error_model_);
    // The communication layer also needs the model: the command delay is applied in UpdateCommandCache (the command write point shared by all packages).
    SetErrorModel(&error_model_);
    RCLCPP_INFO(get_logger(), "误差注入: %s", error_model_.Summary().c_str());
    if (!error_model_.Warning().empty()) {
      RCLCPP_WARN(get_logger(), "%s", error_model_.Warning().c_str());
    }
  } else {
    mj_interface_.SetErrorModel(nullptr);
    SetErrorModel(nullptr);
    if (error_options_.torque_delay_ms > 0.0 || error_options_.drop_probability > 0.0 ||
        error_options_.feedback_hold_ms > 0.0 || error_options_.feedback_delay_ms > 0.0 ||
        error_options_.command_delay_ms > 0.0) {
      RCLCPP_WARN(get_logger(),
                  "errors 下的时序参数已配置但 errors.seed=0（整体关闭），不会生效；"
                  "只加时序（延迟/采样保持）请设 seed>0 并把各误差标准差留 0");
    }
  }
  HandleInterfaceReady();
}

void SimNodeBase::PostComputeControl(const mjModel* m, mjData* d) {
  (void)m;
  // Apply the torque computed N sim steps ago to the current step (equivalent to the whole closed loop lagging by N steps).
  error_model_.ApplyTorqueDelay(d);
}

void SimNodeBase::InitCamera() {
  if (m_ == nullptr || sim_ == nullptr) {
    return;
  }
  // The base body id uses the one cached by MjInterface: InitInterface() always runs before this function,
  // the same name mapping as the depth camera's GetCamIds() below. When InitDataHandle() fails it
  // returns -1, equivalent to "base not found in the XML" -- the camera configuration is skipped.
  const int base_id = mj_interface_.GetBaseBodyId();
  if (base_id < 0) {
    return;
  }
  InitTrackingCamera(base_id);
  InitDepthCamera();
}

void SimNodeBase::InitTrackingCamera(int base_id) {
  const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
  // Distance/azimuth/elevation apply to both the free camera and the tracking camera; fixed cameras use their own <camera> definition.
  sim_->cam.distance = camera_distance_;
  sim_->cam.azimuth = camera_azimuth_;
  sim_->cam.elevation = camera_elevation_;

  if (camera_index_ >= 2) {
    // Fixed camera: Simulate's convention is camera = 2 + fixedcamid (consistent with the [ / ] keys in the window).
    sim_->cam.type = mjCAMERA_FIXED;
    sim_->cam.fixedcamid = camera_index_ - 2;
    sim_->cam.trackbodyid = 0;
    sim_->camera = camera_index_;
    return;
  }
  if (camera_index_ == 0) {
    sim_->cam.type = mjCAMERA_FREE;
    sim_->cam.fixedcamid = -1;
    sim_->cam.trackbodyid = 0;
    sim_->camera = 0;
    return;
  }
  // Default (camera_index = 1): track the robot base, to observe the whole robot's posture and gait right after startup.
  sim_->cam.type = mjCAMERA_TRACKING;
  sim_->cam.trackbodyid = base_id;
  sim_->cam.fixedcamid = -1;
  sim_->camera = 1;
}

void SimNodeBase::InitDepthCamera() {
  if (IsHeadlessMode() && camera_period_us_ > 0) {
    RCLCPP_WARN(get_logger(),
                "headless mode: no render loop; camera image topics will not publish");
  }
  if (mj_interface_.GetCamIds().empty()) {
    return;
  }
  const int cam_id = mj_interface_.GetCamIds()[0];
  const int width = m_->cam_resolution[cam_id * 2];
  const int height = m_->cam_resolution[cam_id * 2 + 1];
  {
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    // Single-robot simulation always uses depth camera slot 0 (also used as the window preview slot,
    // consistent with the pre-change behavior of "always rendering one preview").
    if (!sim_->ConfigureDepthCamera(0, cam_id, width, height)) {
      RCLCPP_ERROR(get_logger(), "Failed to configure depth camera slot for %s", get_name());
      return;
    }
    depth_camera_slot_ = 0;
  }
  if (camera_period_us_ <= 0) {
    // No image topics published: only the window preview is kept (same as before the change).
    return;
  }
  PrepareCameraInfo();
}

void SimNodeBase::Cleanup() { interface_ready_ = false; }

void SimNodeBase::ExchangeMessages(double sync_sim) {
  if (!interface_ready_ || d_ == nullptr) {
    return;
  }

  // Read the current state from MuJoCo and convert it into the project's internal array form.
  mj_interface_.ReadState(d_, q_rel_, dq_rel_, tau_rel_, acc_);

  const int64_t time_us = static_cast<int64_t>(d_->time * 1.0e6);
  // When sim time is reset or the tick has fallen too far behind, realign the publish tick,
  // to avoid not publishing for a long time after time goes backwards, or consecutive catch-up publishing after falling behind.
  if ((d_->time - sync_sim) <= 1.0e-4 ||
      time_us + state_publish_period_us_ < next_pub_time_us_) {
    next_pub_time_us_ = time_us;
    next_cam_pub_time_us_ = time_us;
  }

  if (time_us >= next_pub_time_us_) {
    // Publish the sim state every state_publish_period_us (default 5000 us ≈ 200 Hz).
    next_pub_time_us_ += state_publish_period_us_;

    FillJointStates();
    PublishJointStates();

    FillImu();
    PublishImu();
    PublishExtra(d_);
  }

  if (camera_period_us_ > 0 && time_us >= next_cam_pub_time_us_) {
    next_cam_pub_time_us_ += camera_period_us_;
    PublishDepthCamera();
  }
}

void SimNodeBase::FillJointStates() {
  // Feedback uplink sample-and-hold / pure delay (errors.feedback_*): only changes the published snapshot;
  // q_rel_/dq_rel_/tau_rel_ stay fresh for the PD loop (see the explanation in SimErrorModel.hpp).
  error_model_.ApplyFeedbackDelay(d_->time, q_rel_, dq_rel_, tau_rel_, q_pub_, dq_pub_, tau_pub_);

  // The fill logic is shared with the multi-robot simulation (sim_common/SimStateFill.hpp).
  FillJointStatesMessage(sim_joint_commands_, joint_states_layout_,
                         joint_enabled_requires_enable_control_, enable_control_, q_pub_, dq_pub_,
                         tau_pub_, joint_states_msg_);
}

void SimNodeBase::PublishDepthCamera() {
  // Ask the render thread to capture a depth camera frame, and asynchronously fetch the most recent completed frame.
  // This function is called on the physics thread's path while holding sim_->mtx: TryTakeDepthFrame's timeout must be 0,
  // otherwise the physics thread would hold the lock waiting for the render thread, while the render thread also needs sim_->mtx to build the depth scene,
  // and the camera chain would degrade into "a timeout every period".
  // When no new frame is obtained, reuse the previously fetched buffer (consistent with the pre-change behavior of "publish even when reading old data").
  // headless has no render thread, so fetching a frame can never succeed; skip directly to avoid waiting in vain every period.
  if (IsHeadlessMode()) {
    return;
  }
  if (sim_ == nullptr || depth_camera_slot_ < 0) {
    return;
  }
  sim_->RequestDepthCamera(depth_camera_slot_);
  // stamp_sec out-parameter: updated to the frame content time when a new frame is obtained; unchanged otherwise.
  double stamp_sec = last_depth_stamp_sec_;
  if (sim_->TryTakeDepthFrame(depth_camera_slot_, last_depth_frame_,
                              std::chrono::microseconds(0), depth_rgb_buf_, depth_buf_,
                              depth_width_, depth_height_, stamp_sec)) {
    last_depth_stamp_sec_ = stamp_sec;
  }

  if (!depth_buf_.empty()) {
    PublishImages(depth_rgb_buf_, depth_buf_, depth_width_, depth_height_, last_depth_stamp_sec_);
  }
}

void SimNodeBase::FillImu() {
  // The publish action is done by SimRosNodeBase::PublishImu(); only physical quantities are injected here.
  FillImuMessage(q_rel_, dq_rel_, acc_, imu_data_);
}

void SimNodeBase::PrepareCameraInfo() {
  // Use the first camera (depth_cam); the fill logic is shared with the multi-robot simulation.
  if (mj_interface_.GetCamIds().empty()) {
    return;
  }
  FillCameraInfoMessage(*m_, mj_interface_.GetCamIds()[0], camera_frame_id_, camera_info_msg_);
  camera_info_ready_ = true;
}

}  // namespace sim_common
