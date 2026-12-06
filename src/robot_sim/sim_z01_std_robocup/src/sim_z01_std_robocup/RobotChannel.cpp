#include "sim_z01_std_robocup/RobotChannel.h"

#include <cmath>
#include <utility>

#include "sim_common/control_math.hpp"

namespace sim_z01_std_robocup {
namespace {

// Build the MuJoCo floating-base quaternion (w, x, y, z) from the yaw angle.
void YawToQuat(double yaw, double* quat) {
  quat[0] = std::cos(yaw * 0.5);
  quat[1] = 0.0;
  quat[2] = 0.0;
  quat[3] = std::sin(yaw * 0.5);
}

}  // namespace

RobotChannel::RobotChannel(const RobotModelSpec& spec, const RobotChannelOptions& opts,
                           const rclcpp::NodeOptions& node_options)
    : spec_(spec),
      opts_(opts),
      mj_interface_(opts.mj_config),
      ros_(std::make_shared<sim_common::RobotRosChannel>(opts.ros, node_options)),
      motor_specs_(MotorSpecs().begin(), MotorSpecs().end()),
      q_rel_(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(spec.kJointCount) + 7)),
      dq_rel_(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(spec.kJointCount) + 6)),
      tau_rel_(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(spec.kJointCount) + 6)),
      q_pub_(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(spec.kJointCount) + 7)),
      dq_pub_(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(spec.kJointCount) + 6)),
      tau_pub_(Eigen::VectorXd::Zero(static_cast<Eigen::Index>(spec.kJointCount) + 6)) {}

bool RobotChannel::LoadModel(mjModel* model) {
  ros_->set_camera_period_us(opts_.camera_period_us);
  mj_interface_.LoadMjModel(model);
  if (!mj_interface_.InitDataHandle()) {
    RCLCPP_ERROR(ros_->get_logger(),
                 "MuJoCo 名字映射失败（检查 robot_0X_ 前缀与生成头是否同步）: base=%s",
                 opts_.mj_config.base_name.c_str());
    return false;
  }
  model_ = model;
  ready_ = true;

  if (!opts_.active) {
    // Robots not on the field are parked by Park() at z=-20. The ground geom is an infinite half-space plane, and collision geoms
    // below the ground would generate lots of deep-penetration contacts (measured ncon rising from ~80 to ~850,
    // mj_step 3~4x slower, the whole match running at only ~30% real time). So after model load, contacts are disabled for
    // all geoms of that robot: Park only hides the pose and no longer takes part in physics.
    const int base = mj_interface_.GetBaseBodyId();
    int disabled = 0;
    for (int g = 0; g < model->ngeom; ++g) {
      const int body = model->geom_bodyid[g];
      if (base >= 0 && model->body_rootid[body] == base) {
        model->geom_contype[g] = 0;
        model->geom_conaffinity[g] = 0;
        ++disabled;
      }
    }
    RCLCPP_INFO(ros_->get_logger(),
                "未上场：关闭 %d 个 geom 的碰撞（Park 于 z=-20，避免与无限地面深穿透）",
                disabled);
  }

  // Error injection: after model load, draw constant errors once by errors.seed + robot index (unchanged after Reload).
  // The index is mixed into the seed, so the 6 robots all have different zero offsets / IMU biases.
  error_model_.Configure(opts_.errors);
  if (error_model_.enabled()) {
    error_model_.Init(mj_interface_.GetJointCount(), mj_interface_.GetMotorIds(), model->opt.timestep,
                      static_cast<unsigned int>(spec_.index));
    mj_interface_.SetErrorModel(&error_model_);
    // The communication layer also needs the model: the command delay is applied in UpdateCommandCache (the command write point shared by all packages).
    ros_->SetErrorModel(&error_model_);
    RCLCPP_INFO(ros_->get_logger(), "误差注入: %s", error_model_.Summary().c_str());
    if (!error_model_.Warning().empty()) {
      RCLCPP_WARN(ros_->get_logger(), "%s", error_model_.Warning().c_str());
    }
  } else {
    mj_interface_.SetErrorModel(nullptr);
    ros_->SetErrorModel(nullptr);
    // The single-robot path (SimNodeBase) has this hint, the multi-robot one here didn't -- configured-but-silently-ineffective is harder to track down.
    if (opts_.errors.torque_delay_ms > 0.0 || opts_.errors.drop_probability > 0.0 ||
        opts_.errors.feedback_hold_ms > 0.0 || opts_.errors.feedback_delay_ms > 0.0 ||
        opts_.errors.command_delay_ms > 0.0) {
      RCLCPP_WARN(ros_->get_logger(),
                  "errors 下的时序参数已配置但 errors.seed=0（整体关闭），不会生效；"
                  "只加时序（延迟/采样保持）请设 seed>0 并把各误差标准差留 0");
    }
  }
  return true;
}

void RobotChannel::ApplyTorqueDelay(mjData* data) {
  if (!opts_.active) {
    return;
  }
  error_model_.ApplyTorqueDelay(data);
}

bool RobotChannel::ConfigureCamera(const mjModel* model, mj::Simulate* sim) {
  if (!ready_ || model == nullptr || sim == nullptr || mj_interface_.GetCamIds().empty()) {
    return false;
  }
  sim_ = sim;
  const int cam_id = mj_interface_.GetCamIds()[0];
  const int width = model->cam_resolution[cam_id * 2];
  const int height = model->cam_resolution[cam_id * 2 + 1];
  {
    const std::unique_lock<std::recursive_mutex> lock(sim_->mtx);
    // One depth camera slot per robot (slot number = robot index). The multi-robot scene draws no window preview:
    // 6 streams tiled in the window would cost performance and be pointless.
    depth_slot_ = spec_.index;
    if (!sim_->ConfigureDepthCamera(depth_slot_, cam_id, width, height)) {
      RCLCPP_ERROR(ros_->get_logger(), "深度相机槽位 %d 配置失败", depth_slot_);
      depth_slot_ = -1;
    }
  }
  if (opts_.camera_period_us > 0) {
    ros_->UpdateCameraInfo(*model, cam_id);
  }
  RCLCPP_INFO(ros_->get_logger(), "robot initialized: topics=%s camera_period_us=%ld slot=%d",
              opts_.ros.topic_prefix.c_str(), static_cast<long>(opts_.camera_period_us),
              depth_slot_);
  return true;
}

void RobotChannel::ComputeControl(const mjModel* model, mjData* data) {
  (void)model;
  if (!ready_ || data == nullptr) {
    return;
  }
  if (!opts_.active) {
    // Not on the field: actuator output is always 0; no commands read, no PD run.
    const auto& motor_ids = mj_interface_.GetMotorIds();
    for (int id : motor_ids) {
      if (id >= 0) {
        data->ctrl[id] = 0.0;
      }
    }
    return;
  }
  // Read the current sim positions and velocities for the PD control computation.
  mj_interface_.ReadJointState(data, q_rel_, dq_rel_);
  // Only take the latest frame from the queue and merge it into the cache (may be higher than the sim consumption rate).
  ros_->ConsumeLatestCommand(data->time);

  // Unified torque computation path (same as football_player): feedforward + PD -> motor torque limit -> TN curve.
  const auto& motor_ids = mj_interface_.GetMotorIds();
  const auto& commands = ros_->commands();
  const bool enable_control = ros_->enable_control();
  for (std::size_t i = 0; i < mj_interface_.GetJointCount(); i++) {
    const Eigen::Index idx = static_cast<Eigen::Index>(i);
    const auto& command = commands[i];
    data->ctrl[motor_ids[i]] = sim_common::ComputeJointTorque(
        motor_specs_[i], enable_control && command.enable, command.effort, command.kp, command.kd,
        command.position, q_rel_[idx + 7], command.velocity, dq_rel_[idx + 6]);
  }
}

void RobotChannel::PublishTick(const mjData* data, std::int64_t time_us, bool time_reset) {
  if (!ready_ || data == nullptr || !opts_.active) {
    return;
  }
  // Realign when sim time is reset or the tick falls too far behind, to avoid not publishing for long or consecutive catch-up publishing.
  if (time_reset || time_us + opts_.state_publish_period_us < next_pub_time_us_) {
    next_pub_time_us_ = time_us;
  }
  if (time_us < next_pub_time_us_) {
    return;
  }
  next_pub_time_us_ += opts_.state_publish_period_us;

  mj_interface_.ReadState(data, q_rel_, dq_rel_, tau_rel_, acc_);
  // Feedback uplink sample-and-hold / pure delay (errors.feedback_*): only changes the published snapshot;
  // q_rel_/dq_rel_/tau_rel_ stay fresh for the PD loop. IMU still uses fresh values -- on the real robot
  // IMU and joint feedback are two independent sensors.
  error_model_.ApplyFeedbackDelay(data->time, q_rel_, dq_rel_, tau_rel_, q_pub_, dq_pub_,
                                  tau_pub_);
  ros_->PublishJointStateFrame(q_pub_, dq_pub_, tau_pub_);
  ros_->PublishImuFrame(q_rel_, dq_rel_, acc_);
}

void RobotChannel::CameraTick(std::int64_t time_us, bool time_reset) {
  if (!ready_ || sim_ == nullptr || !opts_.active) {
    return;
  }
  const std::int64_t period_us = ros_->camera_period_us();
  if (period_us <= 0) {
    return;
  }
  if (time_reset || time_us + period_us < next_cam_time_us_) {
    next_cam_time_us_ = time_us;
  }
  if (time_us < next_cam_time_us_) {
    return;
  }
  next_cam_time_us_ += period_us;
  PublishDepthCameraFrame();
}

void RobotChannel::PublishDepthCameraFrame() {
  if (depth_slot_ < 0) {
    return;
  }
  // Ask the render thread to capture a frame; depthcam_wait_us defaults to 0 = no wait (asynchronous);
  // if no new frame is available this round it is skipped (the next round gets it naturally), so the physics thread never blocks on the camera.
  // Note: this function is called while the physics thread holds sim_->mtx. If depthcam_wait_us is set > 0,
  // the physics thread holds the lock waiting for the render thread, while the render side also needs sim_->mtx to build the depth scene,
  // so it waits until the timeout; keep it at 0 unless a synchronous frame fetch is really needed.
  sim_->RequestDepthCamera(depth_slot_);
  double stamp_sec = 0.0;
  if (!sim_->TryTakeDepthFrame(depth_slot_, last_depth_frame_,
                               std::chrono::microseconds(opts_.depthcam_wait_us), depth_rgb_buf_,
                               depth_buf_, depth_width_, depth_height_, stamp_sec)) {
    return;
  }
  ros_->PublishCameraFrame(depth_rgb_buf_, depth_buf_, depth_width_, depth_height_, stamp_sec);
}

void RobotChannel::ReloadToInitial(mjData* data, const SpawnPose& pose) {
  ApplyPose(data, pose);
  // "Torques back to their initial settings": clear the command cache (kp/kd/targets all 0, enable=false),
  // the robot goes back to the disabled state and waits for the control side to send commands again.
  ros_->ClearCommands();
}

void RobotChannel::ApplyPose(mjData* data, const SpawnPose& pose) {
  if (!ready_ || data == nullptr) {
    return;
  }
  if (!ResetBase(data, pose)) {
    return;
  }
  // Also write joint angles and joint velocities: put the whole robot into initial_joint_positions
  // (all 0 by default; can later be replaced with a pose that "sits stably on the ground").
  const auto& qpos_adr = mj_interface_.GetJointQposAdr();
  const auto& dof_adr = mj_interface_.GetJointDofAdr();
  for (std::size_t i = 0; i < qpos_adr.size(); ++i) {
    data->qpos[qpos_adr[i]] =
        i < opts_.initial_joint_positions.size() ? opts_.initial_joint_positions[i] : 0.0;
    data->qvel[dof_adr[i]] = 0.0;
  }
  ForcePublishNextTick();
}

bool RobotChannel::ResetBase(mjData* data, const SpawnPose& pose) {
  if (!ready_ || data == nullptr) {
    return false;
  }
  const int base_qpos = mj_interface_.GetBaseQposAdr();
  const int base_dof = mj_interface_.GetBaseDofAdr();
  if (base_qpos < 0 || base_dof < 0) {
    RCLCPP_WARN(ros_->get_logger(), "基座 free joint 地址无效，位置更新被跳过");
    return false;
  }

  double quat[4];
  YawToQuat(pose.yaw, quat);
  data->qpos[base_qpos + 0] = pose.x;
  data->qpos[base_qpos + 1] = pose.y;
  data->qpos[base_qpos + 2] = pose.z;
  for (int i = 0; i < 4; ++i) {
    data->qpos[base_qpos + 3 + i] = quat[i];
  }
  // Only clear the base velocity: joint velocities/angles stay as is (the /reset_* semantics).
  for (int i = 0; i < 6; ++i) {
    data->qvel[base_dof + i] = 0.0;
  }

  // Clear the solver warm start after teleporting: the contact set has completely changed, and reusing the old warm start would spike contact forces in the first frame.
  // It is solver state rather than robot state, so it does not affect "joint angles/velocities/torques stay unchanged".
  if (data->qacc_warmstart != nullptr && model_ != nullptr) {
    for (int i = 0; i < model_->nv; ++i) {
      data->qacc_warmstart[i] = 0.0;
    }
  }
  ForcePublishNextTick();
  return true;
}

void RobotChannel::Park(mjData* data) {
  if (!ready_ || data == nullptr) {
    return;
  }
  const int base_qpos = mj_interface_.GetBaseQposAdr();
  const int base_dof = mj_interface_.GetBaseDofAdr();
  if (base_qpos < 0 || base_dof < 0) {
    return;
  }
  // Parked below the field, spread out along x, to avoid contact with the pitch/each other.
  double quat[4];
  YawToQuat(0.0, quat);
  data->qpos[base_qpos + 0] = 20.0 + 2.0 * spec_.index;
  data->qpos[base_qpos + 1] = 0.0;
  data->qpos[base_qpos + 2] = -20.0;
  for (int i = 0; i < 4; ++i) {
    data->qpos[base_qpos + 3 + i] = quat[i];
  }
  for (int i = 0; i < 6; ++i) {
    data->qvel[base_dof + i] = 0.0;
  }
  const auto& qpos_adr = mj_interface_.GetJointQposAdr();
  const auto& dof_adr = mj_interface_.GetJointDofAdr();
  for (std::size_t i = 0; i < qpos_adr.size(); ++i) {
    data->qpos[qpos_adr[i]] =
        i < opts_.initial_joint_positions.size() ? opts_.initial_joint_positions[i] : 0.0;
    data->qvel[dof_adr[i]] = 0.0;
  }
  const auto& motor_ids = mj_interface_.GetMotorIds();
  for (int id : motor_ids) {
    if (id >= 0) {
      data->ctrl[id] = 0.0;
    }
  }
  if (!parked_) {
    ros_->ClearCommands();
    parked_ = true;
  }
}

Eigen::Vector2d RobotChannel::BaseXy(const mjData* data) const {
  const int base_qpos = mj_interface_.GetBaseQposAdr();
  if (data == nullptr || base_qpos < 0) {
    return Eigen::Vector2d::Zero();
  }
  return Eigen::Vector2d(data->qpos[base_qpos + 0], data->qpos[base_qpos + 1]);
}

}  // namespace sim_z01_std_robocup
