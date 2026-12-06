#pragma once

// SimStateFill extracts the "MuJoCo state -> ROS message" filling logic into free functions:
// both the single-robot simulation (SimNodeBase) and the multi-robot simulation (sim_z01_std_robocup's
// RobotRosChannel) take the same implementation from here, avoiding two copies of the joint state/IMU semantics.
//
// The inputs of these functions all follow the internal array convention (consistent with robot_header's SystemQ/SystemDq/SystemTau
// ): q = [base_pos(3), base_quat(x,y,z,w)(4), joints(n)],
// dq/tau = [base_vel(3), gyro(3), joints(n)].

#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <Eigen/Core>
#include <robot_interfaces/msg/joint_states.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <yesense_interface/msg/nav_all.hpp>

#include "sim_common/SimRosNodeBase.hpp"
#include "sim_common/quaternion_utils.hpp"

namespace sim_common {

// Write the sim joint states into the JointStates message.
// The order of sim_joint_commands matches the sim joint order of joint_states_layout;
// the enabled semantics are decided by joint_enabled_requires_enable_control (the quadruped package requires
// both enable_control and the joint enable to hold; the humanoid package only looks at the joint enable bit).
inline void FillJointStatesMessage(const std::vector<SimJointCommand>& sim_joint_commands,
                                   const JointStatesLayout& layout,
                                   bool joint_enabled_requires_enable_control,
                                   bool enable_control,
                                   const Eigen::VectorXd& q,
                                   const Eigen::VectorXd& dq,
                                   const Eigen::VectorXd& tau,
                                   robot_interfaces::msg::JointStates& out) {
  const std::size_t n = layout.sim_to_msg_index.size();
  for (std::size_t i = 0; i < n; ++i) {
    const int msg_index = layout.sim_to_msg_index[i];
    if (msg_index < 0) {
      continue;
    }
    auto& state = out.states[static_cast<std::size_t>(msg_index)];
    state.position = q[static_cast<Eigen::Index>(i) + 7];
    state.velocity = dq[static_cast<Eigen::Index>(i) + 6];
    state.effort = tau[static_cast<Eigen::Index>(i) + 6];
    state.enabled = joint_enabled_requires_enable_control
                        ? (enable_control && sim_joint_commands[i].enable)
                        : sim_joint_commands[i].enable;
    state.joint_error = robot_interfaces::msg::JointState::JOINT_ERR_NONE;
    state.error_message.clear();
  }
  // Placeholder joints (unmodeled joints such as head/waist) always publish zero data + no fault.
  for (const auto& placeholder : layout.placeholders) {
    out.states[placeholder.msg_index].joint_error =
        robot_interfaces::msg::JointState::JOINT_ERR_NONE;
    out.states[placeholder.msg_index].error_message.clear();
  }
}

// Write the base pose/velocity/acceleration into NavAll (compatible with the field conventions of the real yesense driver).
inline void FillImuMessage(const Eigen::VectorXd& q,
                           const Eigen::VectorXd& dq,
                           const Eigen::Vector3d& acc,
                           yesense_interface::msg::NavAll& out) {
  // The MuJoCo base attitude quaternion is read by the floating-base convention, then converted into the NavAll Euler angle fields.
  Eigen::Quaterniond quat(q[6], q[3], q[4], q[5]);
  if (quat.norm() < 1.0e-9) {
    quat = Eigen::Quaterniond::Identity();
  } else {
    quat.normalize();
  }
  const Eigen::Vector3d euler = QuaternionToEulerRPY(quat);

  // In NavAll, gyro/euler use the legacy yesense driver's compatible units: angular velocity and Euler angles are both in degrees.
  // robot_rl_manager converts them to rad/s and projected_gravity after subscribing.
  out.pos.longitude = q[0];
  out.pos.latitude = q[1];
  out.pos.altitude = q[2];

  out.vel.vel_e = dq[0];
  out.vel.vel_n = dq[1];
  out.vel.vel_u = dq[2];

  out.acc.x = acc[0];
  out.acc.y = acc[1];
  out.acc.z = acc[2];

  out.quat.q0 = quat.w();
  out.quat.q1 = quat.x();
  out.quat.q2 = quat.y();
  out.quat.q3 = quat.z();

  out.gyro.x = dq[3] * 180.0 / M_PI;
  out.gyro.y = dq[4] * 180.0 / M_PI;
  out.gyro.z = dq[5] * 180.0 / M_PI;

  out.euler.roll = euler[0] * 180.0 / M_PI;
  out.euler.pitch = euler[1] * 180.0 / M_PI;
  out.euler.yaw = euler[2] * 180.0 / M_PI;
}

// Fill CameraInfo with the camera parameters from the model (resolution and fovy are read directly from the model, avoiding manual sync with the XML).
inline void FillCameraInfoMessage(const mjModel& model, int cam_id,
                                  const std::string& frame_id,
                                  sensor_msgs::msg::CameraInfo& out) {
  if (cam_id < 0 || cam_id >= model.ncam) {
    return;
  }
  const int width = model.cam_resolution[cam_id * 2];
  const int height = model.cam_resolution[cam_id * 2 + 1];
  const double fovy = model.cam_fovy[cam_id];

  // Compute the focal length (in pixels). Note mjModel::cam_fovy is in degrees (see mjmodel.h),
  // so it must be converted to radians first, otherwise the camera intrinsics won't match the rendering.
  const double fy = (height / 2.0) / std::tan(fovy * M_PI / 360.0);
  const double fx = fy;  // assume square pixels

  out.header.frame_id = frame_id;
  out.width = width;
  out.height = height;
  out.k[0] = fx;
  out.k[1] = 0.0;
  out.k[2] = width / 2.0;
  out.k[3] = 0.0;
  out.k[4] = fy;
  out.k[5] = height / 2.0;
  out.k[6] = 0.0;
  out.k[7] = 0.0;
  out.k[8] = 1.0;

  // No distortion
  out.d.resize(0);
  out.distortion_model = "plumb_bob";
}

}  // namespace sim_common
