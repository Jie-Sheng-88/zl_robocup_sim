#pragma once

#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <Eigen/Core>

#include "sim_common/SimErrorModel.hpp"

namespace sim_common {

// Construction config of MjInterface. All model-related data is passed in as parameters,
// decoupling this class from the robot_header generated headers (the library stays model-independent).
struct MjInterfaceConfig {
  // Joint/actuator names in the MuJoCo XML (from robot_header kJointsName/kActuatorsName).
  std::vector<std::string> joint_names;
  std::vector<std::string> actuator_names;
  // Base body name (e.g. "torso_link").
  std::string base_name;
  // Sensor names; an empty string means the sensor lookup is skipped.
  std::string orientation_sensor_name;
  std::string vel_sensor_name;
  std::string gyro_sensor_name;
  std::string acc_sensor_name;
  // Depth camera name; not looked up when empty (quadruped / headless humanoid packages).
  std::vector<std::string> camera_names;
  // Whether base position/velocity ground truth is needed (the sim can read it directly; the real robot has no such output):
  // true (humanoid package): reads base qpos/qvel into q[0..2]/dq[0..2] (NavAll pos/vel
  //   outputs ground truth), and requires the base to have a FREE joint -- the source of the ground truth, otherwise initialization fails;
  // false (quadruped package): does not read the base pose (NavAll pos/vel always 0), only requires the base
  //   body to exist.
  bool fill_base_pose{true};
};

// MjInterface wraps the conversion between MuJoCo's raw mjModel/mjData and the project's internal array types.
//
// The order of qpos/qvel/actuator in MuJoCo is determined by the XML and cannot be assumed to naturally match the control system's
// joint_name order. So at initialization indices are looked up by name first, and subsequent control and
// state reads all use these cached indices, avoiding repeated lookups every sim step.
//
// Internal array convention (consistent with robot_header's SystemQ/SystemDq/SystemTau):
// q = [base_pos(3), base_quat(x,y,z,w)(4), joints(n)], n+7 in total;
// dq/tau = [base_vel(3), gyro(3), joints(n)], n+6 in total.
class MjInterface {
 public:
  explicit MjInterface(const MjInterfaceConfig& cfg);
  MjInterface() = default;

  void LoadMjModel(mjModel* model) { model_ = model; }

  // Attach the error model (not owned; nullptr = no injection). The read functions are the single source of q_rel_/dq_rel_/acc_;
  // both the publish path and each package's ComputeControl PD path take values from here, so injecting once in the read
  // functions covers both the "externally published value" and the "encoder value seen by the control loop".
  void SetErrorModel(SimErrorModel* error_model) { error_model_ = error_model; }

  // Parse joint, actuator, base and sensor names from the MuJoCo model and build fast-access indices.
  bool InitDataHandle();

  // Lightweight read: only fills joint positions/velocities (ComputeControl path).
  // Q must support q[i+7] assignment, Dq must support dq[i+6] assignment (any Eigen vector works).
  template <typename Q, typename Dq>
  void ReadJointState(const mjData* data, Q& q, Dq& dq) const;

  // Full read: joints + base pose + quaternion + gyro + accelerometer (ExchangeMessages path).
  template <typename Q, typename Dq, typename Tau>
  void ReadState(const mjData* data, Q& q, Dq& dq, Tau& tau, Eigen::Vector3d& acc) const;

  std::size_t GetJointCount() const { return cfg_.joint_names.size(); }
  const std::vector<int>& GetMotorIds() const { return motor_id_; }
  const std::vector<int>& GetCamIds() const { return depth_cam_id_; }

  // The accessors below are for reset/diagnostics (e.g. teleporting one robot back to its spawn point).
  // Note GetJointQposAdr()/GetJointDofAdr() return qpos/qvel array indices
  // (member names keep the historical *_id_ naming but actually store addresses), in the same order as joint_names.
  int GetBaseBodyId() const { return base_id_; }
  int GetBaseQposAdr() const { return base_qpos_adr_; }
  int GetBaseDofAdr() const { return base_dof_adr_; }
  const std::vector<int>& GetJointQposAdr() const { return joints_pos_id_; }
  const std::vector<int>& GetJointDofAdr() const { return joint_vel_id_; }

 private:
  int GetObjId(mjtObj obj_type, const std::string& obj_name) const;
  bool InitJointIds();
  bool InitBaseIds();
  bool InitSensorIds();
  bool InitCameraIds();

  MjInterfaceConfig cfg_;
  mjModel* model_{nullptr};
  std::vector<int> joints_pos_id_;
  std::vector<int> joint_vel_id_;
  std::vector<int> motor_id_;
  int orientation_sensor_id_{-1};
  int base_vel_sensor_id_{-1};
  int gyro_sensor_id_{-1};
  int acc_sensor_id_{-1};
  int base_id_{-1};
  int base_joint_id_{-1};
  int base_qpos_adr_{-1};
  int base_dof_adr_{-1};
  std::vector<int> depth_cam_id_;
  // Error model (ownership not held). The read functions are const, but this is a pointer to a non-const object,
  // so the error model's internal state (noise cache, delay rings) can still be advanced on the read path.
  SimErrorModel* error_model_{nullptr};
};

template <typename Q, typename Dq>
void MjInterface::ReadJointState(const mjData* data, Q& q, Dq& dq) const {
  for (std::size_t i = 0; i < cfg_.joint_names.size(); ++i) {
    // The real qpos/qvel addresses come from joints_pos_id_/joint_vel_id_, not from using i directly.
    q[i + 7] = data->qpos[joints_pos_id_[i]];
    dq[i + 6] = data->qvel[joint_vel_id_[i]];
    // Error injection: simulates "encoder reading = true value + zero offset + noise". Note this is both the PD
    // feedback source and the source of the published value, so the zero offset really does offset the joint at steady state (same as the real robot).
    if (error_model_ != nullptr) {
      error_model_->PerturbJoint(i, data->time, q[i + 7], dq[i + 6]);
    }
  }
}

template <typename Q, typename Dq, typename Tau>
void MjInterface::ReadState(const mjData* data, Q& q, Dq& dq, Tau& tau,
                            Eigen::Vector3d& acc) const {
  ReadJointState(data, q, dq);
  for (std::size_t i = 0; i < cfg_.joint_names.size(); ++i) {
    // tau currently takes MuJoCo's control input d->ctrl, i.e. the target torque received by the sim actuator.
    tau[i + 6] = data->ctrl[motor_id_[i]];
  }

  if (cfg_.fill_base_pose) {
    for (int i = 0; i < 3; ++i) {
      q[i] = data->qpos[base_qpos_adr_ + i];
      dq[i] = data->qvel[base_dof_adr_ + i];
    }
  }

  // The MuJoCo orientation sensor outputs a quaternion. Here it is reordered to the floating-base field order of the project's SystemQ
  // (MuJoCo is w,x,y,z; SystemQ stores x,y,z,w at 3..6).
  for (int i = 0; i < 4; ++i) {
    q[(i + 3) % 4 + 3] = data->sensordata[model_->sensor_adr[orientation_sensor_id_] + i];
  }
  for (int i = 0; i < 3; ++i) {
    dq[i + 3] = data->sensordata[model_->sensor_adr[gyro_sensor_id_] + i];
    acc[i] = data->sensordata[model_->sensor_adr[acc_sensor_id_] + i];
  }

  // Error injection: IMU bias/white noise/mounting angle/attitude error. Requires q[3..6] and dq[3..5] to be contiguous
  // and addressable (both Eigen::VectorXd and std::vector<double> satisfy this).
  if (error_model_ != nullptr) {
    error_model_->PerturbImu(data->time, &q[3], &dq[3], acc);
  }
}

}  // namespace sim_common
