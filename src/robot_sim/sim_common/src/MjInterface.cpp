#include "sim_common/MjInterface.hpp"

#include <iostream>

namespace sim_common {

MjInterface::MjInterface(const MjInterfaceConfig& cfg) : cfg_(cfg) {}

bool MjInterface::InitDataHandle() {
  if (model_ == nullptr) {
    std::cerr << "Cannot initialize MuJoCo interface: model is null" << std::endl;
    return false;
  }
  // Returns false when any required object is not found, so the upper layer exposes model/header mismatches early.
  return InitJointIds() && InitBaseIds() && InitSensorIds() && InitCameraIds();
}

bool MjInterface::InitJointIds() {
  // These arrays hold MuJoCo internal indices. The order of MuJoCo's qpos/qvel/actuator is determined by the XML
  // and cannot be assumed to equal the array indices of joint_names/actuator_names.
  const std::size_t n = cfg_.joint_names.size();
  joints_pos_id_.assign(n, -1);
  joint_vel_id_.assign(n, -1);
  motor_id_.assign(n, -1);

  for (std::size_t i = 0; i < n; ++i) {
    // Look up qpos/qvel addresses by joint name, for fast reads of joint positions and velocities later.
    const int joint_id = GetObjId(mjOBJ_JOINT, cfg_.joint_names[i]);
    if (joint_id == -1) {
      return false;
    }
    joints_pos_id_[i] = model_->jnt_qposadr[joint_id];
    joint_vel_id_[i] = model_->jnt_dofadr[joint_id];

    // Look up the actuator id by actuator name, for writing d->ctrl later.
    // Torque command limits are not read here: they are carried by motor_spec::MotorSpec's max_torque,
    // and the quadruped/humanoid simulations share the same torque computation path.
    const int actuator_id = GetObjId(mjOBJ_ACTUATOR, cfg_.actuator_names[i]);
    if (actuator_id == -1) {
      return false;
    }
    motor_id_[i] = actuator_id;
  }
  return true;
}

bool MjInterface::InitBaseIds() {
  base_id_ = GetObjId(mjOBJ_BODY, cfg_.base_name);
  if (base_id_ == -1) {
    return false;
  }
  if (!cfg_.fill_base_pose) {
    return true;
  }
  if (model_->body_jntnum[base_id_] > 0) {
    base_joint_id_ = model_->body_jntadr[base_id_];
    base_qpos_adr_ = model_->jnt_qposadr[base_joint_id_];
    base_dof_adr_ = model_->jnt_dofadr[base_joint_id_];

    // (Optional) confirm it is a free joint
    if (model_->jnt_type[base_joint_id_] != mjJNT_FREE) {
      std::cerr << "Warning: base joint is not FREE type!" << std::endl;
    }
  } else {
    std::cerr << "No joint attached to base body!" << std::endl;
    return false;
  }
  return true;
}

bool MjInterface::InitSensorIds() {
  // Sensor names match the sensor names in the XML.
  if (!cfg_.orientation_sensor_name.empty()) {
    orientation_sensor_id_ = GetObjId(mjOBJ_SENSOR, cfg_.orientation_sensor_name);
    if (orientation_sensor_id_ == -1) {
      return false;
    }
  }
  if (!cfg_.vel_sensor_name.empty()) {
    base_vel_sensor_id_ = GetObjId(mjOBJ_SENSOR, cfg_.vel_sensor_name);
    if (base_vel_sensor_id_ == -1) {
      return false;
    }
  }
  if (!cfg_.gyro_sensor_name.empty()) {
    gyro_sensor_id_ = GetObjId(mjOBJ_SENSOR, cfg_.gyro_sensor_name);
    if (gyro_sensor_id_ == -1) {
      return false;
    }
  }
  if (!cfg_.acc_sensor_name.empty()) {
    acc_sensor_id_ = GetObjId(mjOBJ_SENSOR, cfg_.acc_sensor_name);
    if (acc_sensor_id_ == -1) {
      return false;
    }
  }
  return true;
}

bool MjInterface::InitCameraIds() {
  // Depth camera (only the add_head/parallel models contain a camera).
  for (const auto& camera_name : cfg_.camera_names) {
    const int cam_id = GetObjId(mjOBJ_CAMERA, camera_name);
    if (cam_id == -1) {
      return false;
    }
    depth_cam_id_.push_back(cam_id);
  }
  return true;
}

int MjInterface::GetObjId(mjtObj obj_type, const std::string& obj_name) const {
  if (obj_name.empty()) {
    std::cerr << "Required MuJoCo object name is empty, type=" << obj_type << std::endl;
    return -1;
  }
  // A failed MuJoCo name lookup usually means robot_header and the XML model don't match.
  const int tmp_id = mj_name2id(model_, obj_type, obj_name.c_str());
  if (tmp_id == -1) {
    std::cerr << "Type: " << obj_type << ", name: " << obj_name
              << " not found in the XML file!" << std::endl;
    return -1;
  }
  return tmp_id;
}

}  // namespace sim_common
