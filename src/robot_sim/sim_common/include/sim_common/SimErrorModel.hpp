#pragma once

// Simulation error injection: turns MuJoCo "ground truth" into "sensor readings", and simulates actuation delay and feedback reporting delay.
//
// Semantics (same as the real robot): this class replaces the "encoder + driver" layer, and errors enter the sim's internal
// PD loop. So at steady state the joint **true value** deviates from the command (q_true ≈ q_des − zero offset), while the externally
// **published value equals the command** -- exactly what happens on the real robot when the zero calibration is wrong.
//
// There are only three injection points:
//   MjInterface::ReadJointState -> PerturbJoint (joint measurement)
//   MjInterface::ReadState      -> PerturbImu   (IMU measurement)
//     -- the two above are in the single source of q_rel_/dq_rel_/acc_; both the publish path and each package's ComputeControl
//        PD path read from them, so one injection covers both the "published value" and the "control loop".
//   SimErrorModel::ApplyTorqueDelay -> called by MujocoSimBase::PostComputeControl
//     (d->ctrl has just been written and MuJoCo has not yet read it to compute actuator_force).
//   SimErrorModel::ApplyFeedbackDelay -> called where publishing is filled in (SimNodeBase::FillJointStates /
//     RobotChannel::PublishTick); **only affects the published snapshot, never the PD loop**.
//
// Sampling rules:
//   - constant errors (zero offset/bias/mounting angle/attitude error) are drawn once in Init() and stay fixed for the whole process;
//     after GUI Reload it is still the same "individual";
//   - white noise is keyed by d->time, drawn once per sim step and cached -- within one step PD and publishing must read
//     the same sample (the same encoder), which is also the precondition for "same seed + same dt is bit-for-bit reproducible".
//
// Explicitly not done (non-goals, open separately when needed):
//   - bias is constant, no random walk / thermal drift;
//   - no encoder quantization error;
//   - does not modify mjModel physical parameters (mass/CoM/friction), does not call mj_setConst.
//
// This file stays ROS-independent (depends only on Eigen + mujoco), so MjInterface.hpp can
// include it directly without dragging the ROS message layer into the physics interface layer.

#include <cstddef>
#include <random>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "sim_common/SimJointCommand.hpp"

namespace sim_common {

// Mapping of the YAML `errors.*` group. All defaults are 0; seed == 0 means fully disabled (including delays).
struct SimErrorOptions {
  unsigned int seed{0};

  // ---- Joint measurement (encoder) ----
  // Optional: explicitly specify per-joint zero offsets (length = joint count); when non-empty it overrides joint_zero_offset_std_rad.
  std::vector<double> joint_zero_offset_rad;
  double joint_zero_offset_std_rad{0.0};
  double joint_pos_noise_std_rad{0.0};
  double joint_vel_noise_std_rad_s{0.0};

  // ---- IMU ----
  double mount_std_deg{0.0};         // mounting angle error (independent per axis)
  double gyro_bias_std_rad_s{0.0};
  double acc_bias_std_m_s2{0.0};
  double gyro_noise_std_rad_s{0.0};
  double acc_noise_std_m_s2{0.0};
  double att_bias_std_deg{0.0};      // AHRS attitude estimate constant error (applies to the attitude output only)
  double att_noise_std_deg{0.0};

  // ---- Timing (torque delay: inside the loop) ----
  // What is delayed is d->ctrl, i.e. the "computed torque". It sits **inside the loop**: the damping term kd·q̇ is delayed too,
  // which is equivalent to "delayed damping" and directly eats phase margin, so the magnitude must be very small (sub-ms to a few ms).
  // The measured 25~40 ms command delay **does not belong here**; see command_delay_ms below.
  double torque_delay_ms{0.0};
  double drop_probability{0.0};      // probability [0,1) of dropping a frame at each sim step

  // ---- Timing (command delay: reference path) ----
  // What is delayed is the whole command frame (target position/velocity/feedforward/gains), while PD is still computed with the **current** state -- same as
  // the real robot: the driver receives the target from Δ ago, but closes PD with its own local encoder. Because the delay is outside the loop,
  // it only makes tracking lag without losing phase margin, so it can be set to tens of ms.
  // This is the right place for the 25~40 ms of "command published -> torque applied" (including the bus/gateway pipeline).
  double command_delay_ms{0.0};

  // ---- Timing (feedback uplink) ----
  // On the real robot the driver publishes JointStates at a fixed rate, but the low-level motor snapshot refreshes more slowly (measured 86.8~199 Hz,
  // while publishing is 200 Hz), showing up as whole frames repeated bit-for-bit. feedback_hold_ms reproduces this "sample-and-hold",
  // feedback_delay_ms reproduces the pure delay of the feedback link. Both only change the published snapshot, not the PD loop.
  //
  // Note: sample-and-hold itself already implies an average lag of hold/2 (11.5 ms -> +5.8 ms); when calibrating, use only
  // one of them to fit the same observed lag; enabling both double-counts.
  double feedback_hold_ms{0.0};     // 0 = refresh on every publish (no hold)
  double feedback_delay_ms{0.0};    // 0 = no delay
};

// Torque delay ring: hands "this step's computed actuator torque" to MuJoCo N steps later.
//
// **It sits inside the loop**: it delays the computed torque, which also delays the damping term kd·q̇ -- this is "delayed damping",
// directly eating phase margin. So the magnitude must be very small (sub-ms to a few ms); at a dozen-plus ms simple joint control starts to jitter,
// and at tens of ms it will diverge. To reproduce the measured 25~40 ms command delay use CommandDelay, which is outside the loop.
//
// Only operates on double arrays and actuator indices, decoupled from mjData, for easy unit testing.
//
// Time semantics must have three states (checking only "time advanced" would miss GUI Reset):
//   advanced -> push this step's value, pop the value from N steps ago and write it back;
//   equal    -> only write back the currently applied value (mj_forward every round while paused, mj_forward after /reload_*);
//   rewound  -> clear and refill the ring (GUI Reset sets sim time back to 0, dragging the history timeline).
class TorqueDelay {
 public:
  // When steps <= 0 the whole class degenerates into a bypass (reads/writes nothing).
  void Init(int steps, double drop_probability, unsigned int seed);
  // Replace in place the ctrl of count actuators (indices actuator_ids) with the delayed values.
  void Apply(std::size_t count, const int* actuator_ids, double* ctrl, double time);

  int steps() const { return steps_; }
  bool bypass() const { return steps_ <= 0; }

 private:
  // Fill the whole ring with the current value and reset progress: shared by lazy initialization and "time rewound", ensuring it never emits
  // stale torques from the previous run, and never introduces an N-step zero-torque transient after startup/Reload.
  void Refill(std::size_t count, const int* actuator_ids, double* ctrl);

  int steps_{0};
  std::vector<double> ring_;      // ring buffer of steps_ × count_
  std::vector<double> applied_;   // currently applied values (written back unchanged when "time did not advance")
  std::size_t count_{0};
  std::size_t write_index_{0};    // points to the oldest frame in the ring
  double last_time_{0.0};
  bool started_{false};
  std::mt19937 drop_rng_{0};
  std::uniform_real_distribution<double> drop_dist_{0.0, 1.0};
  double drop_probability_{0.0};
};

// Command delay: hands the whole "command frame" (target position/velocity/feedforward/gains) to the controller delayed by Δ in sim time,
// while PD is still computed with the **current** q/dq.
//
// This is the essential difference from TorqueDelay, and why it can be set to tens of ms:
//   real robot  τ = kp·(q_target(t−Δ) − q_enc(t)) + kd·(v_target(t−Δ) − v_enc(t)) + τ_ff(t−Δ)
//                       ↑ only the reference is delayed  ↑ the encoder is local to the driver, so it is fresh
//   this class  τ = PD(delayed command frame, current q/dq)   -- the delay is on the reference path (outside the loop), it only makes tracking
//                                                             lag without consuming phase margin
//   TorqueDelay delays the computed torque, which also delays kd·q̇ (delayed damping), directly eating phase margin
//
// The measured "command published -> torque applied" 25~40 ms belongs to this class, not to TorqueDelay.
//
// Indexed by time rather than by step: UpdateCommandCache is only called **when there is a new command** (~200 Hz),
// while ComputeControl reads every step (500 Hz); the two rates differ, and only indexing by d->time aligns them.
// The three-state time semantics are the same as TorqueDelay (advanced/equal/rewound).
class CommandDelay {
 public:
  // Degenerates into a bypass (Apply only copies) when delay_seconds <= 0 or joint_count == 0.
  void Init(std::size_t joint_count, double delay_seconds);
  bool bypass() const { return !has_delay_ || joint_count_ == 0; }
  double delaySeconds() const { return delay_seconds_; }

  // fresh is the just-merged "latest reference"; out gets the frame at time (time − Δ).
  void Apply(double time, const std::vector<SimJointCommand>& fresh,
             std::vector<SimJointCommand>& out);

 private:
  // Refill and reset progress: shared by Init and "time rewound", ensuring no stale frames are emitted after startup/Reload.
  void Reset(double time, const std::vector<SimJointCommand>& fresh,
             std::vector<SimJointCommand>& out);
  void PushSnapshot(double time, const std::vector<SimJointCommand>& fresh);
  // Take the newest frame before (time − Δ); if the ring has nothing older, fall back to the oldest frame.
  void LookupDelayed(double time, std::vector<SimJointCommand>& out) const;

  double delay_seconds_{0.0};
  bool has_delay_{false};
  std::size_t joint_count_{0};

  // The history ring is pushed at the command arrival tick. 128 entries is about 0.64 s at 200 Hz and about 0.26 s at 500 Hz,
  // far more than any reasonable command delay (measured max 40 ms), and far less than the per-instance memory budget.
  static constexpr std::size_t kRingCapacity = 128;
  std::vector<double> ring_time_;
  std::vector<std::vector<SimJointCommand>> ring_;
  std::size_t ring_head_{0};   // next write position
  std::size_t ring_count_{0};  // number of valid entries filled
  double last_time_{0.0};
  bool started_{false};
};

// Feedback uplink "sample-and-hold + pure delay", reproducing the real-robot phenomenon that "the driver publishes at a fixed tick while the low-level motor snapshot
// refreshes more slowly" (measured low-level refresh 86.8~199 Hz, publishing fixed at 200 Hz, showing up as whole frames repeated bit-for-bit).
//
// The real-robot chain has two stages: the bus polls once per hold period and gets back data from delay ago, then the driver re-sends it unchanged at the publish
// tick. So this class also has two stages -- first take the (time - delay) snapshot from the history ring, then decide per hold period
// whether to advance the "report register" to that snapshot. When both hold and delay are 0 the whole class degenerates into a bypass.
//
// Two key differences from TorqueDelay:
//   1. **By sim time rather than integer steps**. 11.5 ms is not an integer multiple of timestep=2 ms, and the real quantization
//      comes from the publish tick (5 ms grid), so it neither can nor should be rounded to steps.
//   2. **Refresh times use "absolute next-time accumulation"** (next_sample_time_ += hold), not "refresh when more than hold has passed
//      since the last refresh". The latter gets phase-locked to the publish grid: a 5 ms grid with an 11.5 ms hold always gives 15 ms intervals
//      (66.7 Hz), while reproducing the measured 10/15 ms mix (mean 11.52 ms = 86.8 Hz) relies precisely on the refresh time
//      drifting continuously relative to the grid (11.5/5 = 2.3, drifting 1.5 ms per round). The driver-side ethercatWorkerLoop's
//      next_wake accumulation does the same thing.
//
// Time semantics follow TorqueDelay's three states (see above): advanced follows the rules above; equal writes back the previous
// report value unchanged (while paused, every round's mj_forward goes through the publish path); rewound clears and resamples (GUI Reset).
class FeedbackDelay {
 public:
  // Degenerates into a bypass (Apply only copies) when hold_seconds <= 0 and delay_seconds <= 0.
  void Init(double hold_seconds, double delay_seconds);
  // Refill and reset progress: shared by Init and "time rewound", ensuring no zero or stale values are emitted after startup/Reload.
  void Reset(double time, const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
             const Eigen::VectorXd& tau);

  bool bypass() const { return !has_hold_ && !has_delay_; }
  bool has_hold() const { return has_hold_; }
  bool has_delay() const { return has_delay_; }
  double holdSeconds() const { return hold_seconds_; }
  double delaySeconds() const { return delay_seconds_; }

  // Convert the current true values (q, dq, tau) into "driver-reported values" written to out_*. Copied bit-for-bit when bypass().
  void Apply(double time, const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
             const Eigen::VectorXd& tau, Eigen::VectorXd& q_out, Eigen::VectorXd& dq_out,
             Eigen::VectorXd& tau_out);

 private:
  // Push one snapshot of true values (history is only needed when has_delay_).
  void PushSnapshot(double time, const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
                    const Eigen::VectorXd& tau);
  // Take the newest snapshot before (time - delay_seconds_); if the ring has nothing older, fall back to the oldest one.
  void LookupDelayed(double time, Eigen::VectorXd& q, Eigen::VectorXd& dq,
                     Eigen::VectorXd& tau) const;

  double hold_seconds_{0.0};
  double delay_seconds_{0.0};
  bool has_hold_{false};
  bool has_delay_{false};

  // History ring (only used when has_delay_). Pushed at the publish tick; capacity is enough for common delays
  // (512 entries × 5 ms publish period ≈ 2.5 s).
  static constexpr std::size_t kRingCapacity = 512;
  std::vector<double> ring_time_;
  std::vector<Eigen::VectorXd> ring_q_;
  std::vector<Eigen::VectorXd> ring_dq_;
  std::vector<Eigen::VectorXd> ring_tau_;
  std::size_t ring_head_{0};  // next write position
  std::size_t ring_count_{0}; // number of valid entries filled

  // Report register
  Eigen::VectorXd held_q_, held_dq_, held_tau_;
  double next_sample_time_{0.0};
  double last_time_{0.0};
  bool started_{false};

  // Self-check: hold only makes sense if it is larger than the publish period (3 ms with a 5 ms publish period means refreshing every tick).
  // SimErrorModel doesn't know the publish period, so it can only be observed from the actual call interval, same approach as the
  // RK4 self-check in ApplyTorqueDelay.
  double min_forward_dt_{0.0};
  int forward_count_{0};
  bool hold_warned_{false};
};

class SimErrorModel {
 public:
  // Read YAML parameters; when seed == 0, enabled() is false and all subsequent injections are no-ops.
  void Configure(const SimErrorOptions& options);

  // Called after the model is loaded (both on initial load and on GUI Reload). motor_ids are actuator indices,
  // timestep is m->opt.timestep (delays are rounded to an integer number of sim steps). seed_index is used to derive
  // different seeds for multiple robots (pass 0 for a single robot), so the 6 robots don't have exactly the same errors.
  void Init(std::size_t joint_count, const std::vector<int>& motor_ids, double timestep,
            unsigned int seed_index = 0);

  bool enabled() const { return enabled_; }
  bool hasTorqueDelay() const { return !torque_delay_.bypass(); }
  int torqueDelaySteps() const { return torque_delay_.steps(); }
  bool hasFeedbackDelay() const { return !feedback_.bypass(); }
  bool hasCommandDelay() const { return !command_delay_.bypass(); }
  const FeedbackDelay& feedbackDelay() const { return feedback_; }

  // For the startup log: a one-line summary; when Warning() is non-empty the caller should print it at WARN level.
  std::string Summary() const;
  std::string Warning() const { return warning_; }

  // ---- Measurement error injection (called by MjInterface's read functions) ----
  // Joint i: q_meas = q + constant zero offset + position white noise; dq_meas likewise.
  void PerturbJoint(std::size_t i, double time, double& q, double& dq);
  // IMU: quat_xyzw points to 4 components, order (x, y, z, w), consistent with q[3..6] of SystemQ.
  //
  // Composition rule (uniformly right-multiplied in the body frame; differs from left-multiplication only by second-order terms at small angles):
  //   mount  : mounting angle error (body frame -> IMU frame), right-multiplied for attitude, left-multiplied for vectors;
  //   att    : AHRS attitude estimate error, **applies to attitude only**, does not touch gyro/accel;
  //   q_pub  = q_true ⊗ q_mount ⊗ q_att ⊗ q_noise   (output normalized)
  //   gyro   = q_mount · gyro_true + b_g + n_g
  //   acc    = q_mount · acc_true  + b_a + n_a
  void PerturbImu(double time, double* quat_xyzw, double* gyro, Eigen::Vector3d& acc);

  // ---- Actuation delay (called by MujocoSimBase::PostComputeControl) ----
  void ApplyTorqueDelay(mjData* data);

  // ---- Command delay (called by SimRosNodeBase::UpdateCommandCache) ----
  // Delay the "just-merged latest reference" by command_delay_ms before writing it to out (read by ComputeControl).
  // It lives in the communication layer because that is the only command write point shared by all sim packages; the PD loop itself is unaffected.
  void ApplyCommandDelay(double time, const std::vector<SimJointCommand>& fresh,
                         std::vector<SimJointCommand>& out);

  // ---- Feedback uplink sample-and-hold / delay (called where publishing is filled in; only affects the published snapshot) ----
  // Callers (SimNodeBase::FillJointStates / RobotChannel::PublishTick) must write the result into an
  // **independent vector** before passing it to FillJointStatesMessage; never modify q_rel_ in place -- that would pollute the PD loop.
  void ApplyFeedbackDelay(double time, const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
                          const Eigen::VectorXd& tau, Eigen::VectorXd& q_out,
                          Eigen::VectorXd& dq_out, Eigen::VectorXd& tau_out);

  // Diagnostics/observability (for tests)
  double jointZeroOffset(std::size_t i) const;
  const Eigen::Vector3d& gyroBias() const { return gyro_bias_; }
  const Eigen::Vector3d& accBias() const { return acc_bias_; }
  const Eigen::Quaterniond& mountQuat() const { return mount_quat_; }
  const Eigen::Quaterniond& attitudeBiasQuat() const { return att_bias_quat_; }

 private:
  // White noise is keyed by d->time: only resampled when time changes; all reads within the same step share the same set of samples.
  void RefreshStepNoise(double time);
  // Draw a quaternion corresponding to a small three-axis angle error (each axis i.i.d.).
  Eigen::Quaterniond DrawSmallRotation(double std_deg);

  SimErrorOptions options_{};
  bool enabled_{false};
  bool joint_errors_active_{false};  // whether joint errors actually change values (skipped when all 0)
  bool imu_errors_active_{false};

  std::size_t joint_count_{0};
  std::vector<int> motor_ids_;
  double timestep_{0.0};

  // Constant errors (drawn once at Init)
  std::vector<double> joint_zero_offset_;
  Eigen::Vector3d gyro_bias_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acc_bias_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond mount_quat_{Eigen::Quaterniond::Identity()};
  Eigen::Quaterniond att_bias_quat_{Eigen::Quaterniond::Identity()};

  // Per-step white noise (cached by time)
  double noise_time_{0.0};
  bool noise_valid_{false};
  std::vector<double> joint_pos_noise_;
  std::vector<double> joint_vel_noise_;
  Eigen::Vector3d gyro_noise_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acc_noise_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond att_noise_quat_{Eigen::Quaterniond::Identity()};

  TorqueDelay torque_delay_;
  CommandDelay command_delay_;
  FeedbackDelay feedback_;
  std::mt19937 rng_{0};
  std::normal_distribution<double> normal_{0.0, 1.0};
  std::string warning_;
  // Delays are implemented as "N sim steps", so the actual delay depends on "exactly one control callback per step".
  // If the integrator is changed to RK4 (4 callbacks per step) or the timestep doesn't match the timing, a warning is issued once here.
  double check_time_{0.0};
  bool check_time_valid_{false};
  bool timestep_warned_{false};
};

}  // namespace sim_common
