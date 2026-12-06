#include "sim_common/SimErrorModel.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace sim_common {
namespace {

// Tolerance for the "advanced/equal/rewound" criterion of d->time. d->time is accumulated as k·dt, and repeated calls
// within the same step (mj_forward every round while paused) pass exactly the same value, so a very small absolute tolerance is enough.
constexpr double kTimeEps = 1e-9;

constexpr double kDegToRad = M_PI / 180.0;

}  // namespace

//---------------------------------- TorqueDelay ------------------------------------------------

void TorqueDelay::Init(int steps, double drop_probability, unsigned int seed) {
  steps_ = std::max(0, steps);
  drop_probability_ = std::clamp(drop_probability, 0.0, 1.0);
  drop_rng_.seed(seed);
  drop_dist_.reset();
  ring_.clear();
  applied_.clear();
  count_ = 0;
  write_index_ = 0;
  started_ = false;
}

void TorqueDelay::Refill(std::size_t count, const int* actuator_ids, double* ctrl) {
  applied_.assign(count, 0.0);
  for (std::size_t i = 0; i < count; ++i) {
    applied_[i] = ctrl[actuator_ids[i]];
  }
  // Fill every frame with the current value: this way the values "popped out" during the first N steps equal the current value, the delay starts from steady state,
  // and no N-step zero-torque transient is introduced after startup/Reload.
  ring_.resize(static_cast<std::size_t>(steps_) * count);
  for (int frame = 0; frame < steps_; ++frame) {
    std::copy(applied_.begin(), applied_.end(), ring_.begin() + static_cast<std::size_t>(frame) * count);
  }
  write_index_ = 0;
  started_ = true;
}

void TorqueDelay::Apply(std::size_t count, const int* actuator_ids, double* ctrl, double time) {
  if (bypass() || count == 0 || actuator_ids == nullptr || ctrl == nullptr) {
    return;
  }

  const auto hold_current = [&]() {
    for (std::size_t i = 0; i < count; ++i) {
      ctrl[actuator_ids[i]] = applied_[i];
    }
  };

  // First call, or the actuator count changed (different actuator table after model reload): restart the ring.
  if (!started_ || count != count_) {
    count_ = count;
    Refill(count, actuator_ids, ctrl);
    last_time_ = time;
    return;  // the ring holds only current values, equivalent to no delay for this step
  }

  const double dt = time - last_time_;
  if (dt < -kTimeEps) {
    // Time rewound (GUI Reset sets sim time back to 0, dragging the history timeline): clear and refill the ring, otherwise
    // torques left over from the previous run would be emitted.
    Refill(count, actuator_ids, ctrl);
    last_time_ = time;
    return;
  }

  if (dt <= kTimeEps) {
    // Time did not advance (mj_forward every round while paused, mj_forward after /reload_* and ball reset):
    // overwrite the torque newly computed this step, keep the currently applied value, and don't advance the ring.
    hold_current();
    return;
  }

  // Normal stepping: this frame is dropped with some probability -- physically a dropped frame means "the driver received no new command this tick
  // and keeps executing the previous frame", showing up as the applied value staying unchanged.
  if (drop_probability_ > 0.0 && drop_dist_(drop_rng_) < drop_probability_) {
    hold_current();
    last_time_ = time;
    return;
  }

  // Pop the oldest frame in the ring as this step's applied value, then write this step's new value into that slot.
  double* oldest = ring_.data() + write_index_ * count;
  for (std::size_t i = 0; i < count; ++i) {
    applied_[i] = oldest[i];
    oldest[i] = ctrl[actuator_ids[i]];
    ctrl[actuator_ids[i]] = applied_[i];
  }
  write_index_ = (write_index_ + 1) % static_cast<std::size_t>(steps_);
  last_time_ = time;
}

//---------------------------------- CommandDelay -------------------------------------------------

void CommandDelay::Init(std::size_t joint_count, double delay_seconds) {
  delay_seconds_ = std::max(0.0, delay_seconds);
  has_delay_ = delay_seconds_ > 0.0;
  joint_count_ = joint_count;

  ring_time_.assign(kRingCapacity, 0.0);
  ring_.assign(kRingCapacity, std::vector<SimJointCommand>());
  ring_head_ = 0;
  ring_count_ = 0;
  last_time_ = 0.0;
  started_ = false;
}

void CommandDelay::Reset(double time, const std::vector<SimJointCommand>& fresh,
                         std::vector<SimJointCommand>& out) {
  out = fresh;
  last_time_ = time;
  started_ = true;

  // Fill the whole history ring with the current frame: this way the first "take the frame from Δ ago" after startup/Reload gets the current value,
  // without introducing a Δ-long stale-reference transient (same consideration as TorqueDelay::Refill).
  ring_.assign(kRingCapacity, fresh);
  ring_time_.assign(kRingCapacity, time);
  ring_head_ = 0;
  ring_count_ = kRingCapacity;
}

void CommandDelay::PushSnapshot(double time, const std::vector<SimJointCommand>& fresh) {
  ring_time_[ring_head_] = time;
  ring_[ring_head_] = fresh;
  ring_head_ = (ring_head_ + 1) % kRingCapacity;
  ring_count_ = std::min(ring_count_ + 1, kRingCapacity);
}

void CommandDelay::LookupDelayed(double time, std::vector<SimJointCommand>& out) const {
  if (ring_count_ == 0) {
    return;  // should not happen (Reset already filled it); conservatively leave out unchanged
  }

  const double target = time - delay_seconds_;
  // Oldest entry: at ring_head_ (the next write position) when the ring is full, 0 when not full.
  std::size_t index = (ring_count_ == kRingCapacity) ? ring_head_ : 0;
  for (std::size_t n = 0; n < ring_count_; ++n) {
    const std::size_t i = (ring_head_ + kRingCapacity - 1 - n) % kRingCapacity;
    if (ring_time_[i] <= target + kTimeEps) {
      index = i;  // scanning back from the newest, the first hit is "the newest frame before Δ"
      break;
    }
  }
  // Nothing old enough in the ring (just Reset, or Δ exceeds the history length): fall back to the oldest frame, no error.

  out = ring_[index];
}

void CommandDelay::Apply(double time, const std::vector<SimJointCommand>& fresh,
                         std::vector<SimJointCommand>& out) {
  if (bypass()) {
    out = fresh;  // bypass: only copy
    return;
  }

  // First call, or the joint count changed (model reload): restart the ring.
  if (!started_ || joint_count_ != fresh.size()) {
    joint_count_ = fresh.size();
    Reset(time, fresh, out);
    return;
  }

  const double dt = time - last_time_;
  if (dt < -kTimeEps) {
    // Time rewound (GUI Reset / /reset_*): clear and refill the ring, otherwise reference values from the previous run would be emitted.
    Reset(time, fresh, out);
    return;
  }
  if (dt <= kTimeEps) {
    // Time did not advance: the same frame merged repeatedly (mj_forward every round while paused). Don't advance the ring,
    // and don't change out either -- keep the delayed reference given last time.
    return;
  }

  PushSnapshot(time, fresh);
  LookupDelayed(time, out);
  last_time_ = time;
}

//---------------------------------- FeedbackDelay ------------------------------------------------

void FeedbackDelay::Init(double hold_seconds, double delay_seconds) {
  hold_seconds_ = std::max(0.0, hold_seconds);
  delay_seconds_ = std::max(0.0, delay_seconds);
  has_hold_ = hold_seconds_ > 0.0;
  has_delay_ = delay_seconds_ > 0.0;

  ring_time_.assign(kRingCapacity, 0.0);
  ring_q_.assign(kRingCapacity, Eigen::VectorXd());
  ring_dq_.assign(kRingCapacity, Eigen::VectorXd());
  ring_tau_.assign(kRingCapacity, Eigen::VectorXd());
  ring_head_ = 0;
  ring_count_ = 0;

  held_q_.resize(0);
  held_dq_.resize(0);
  held_tau_.resize(0);
  next_sample_time_ = 0.0;
  last_time_ = 0.0;
  started_ = false;
  min_forward_dt_ = 0.0;
  forward_count_ = 0;
  hold_warned_ = false;
}

void FeedbackDelay::Reset(double time, const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
                          const Eigen::VectorXd& tau) {
  held_q_ = q;
  held_dq_ = dq;
  held_tau_ = tau;
  next_sample_time_ = time + hold_seconds_;
  last_time_ = time;
  started_ = true;

  // Fill the whole history ring with the current value: this way the first "take the one from delay ago" after startup/Reload gets the current value,
  // without introducing a delay-long stale-value transient (same consideration as TorqueDelay::Refill).
  if (has_delay_) {
    ring_time_.assign(kRingCapacity, time);
    ring_q_.assign(kRingCapacity, q);
    ring_dq_.assign(kRingCapacity, dq);
    ring_tau_.assign(kRingCapacity, tau);
    ring_head_ = 0;
    ring_count_ = kRingCapacity;
  } else {
    ring_count_ = 0;
  }
}

void FeedbackDelay::PushSnapshot(double time, const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
                                 const Eigen::VectorXd& tau) {
  ring_time_[ring_head_] = time;
  ring_q_[ring_head_] = q;
  ring_dq_[ring_head_] = dq;
  ring_tau_[ring_head_] = tau;
  ring_head_ = (ring_head_ + 1) % kRingCapacity;
  ring_count_ = std::min(ring_count_ + 1, kRingCapacity);
}

void FeedbackDelay::LookupDelayed(double time, Eigen::VectorXd& q, Eigen::VectorXd& dq,
                                  Eigen::VectorXd& tau) const {
  if (ring_count_ == 0) {
    // Should not happen (Reset already filled it); conservatively leave the register unchanged.
    return;
  }

  const double target = time - delay_seconds_;
  // Oldest entry: at ring_head_ (the next write position) when the ring is full, 0 when not full.
  std::size_t index = (ring_count_ == kRingCapacity) ? ring_head_ : 0;
  for (std::size_t n = 0; n < ring_count_; ++n) {
    const std::size_t i = (ring_head_ + kRingCapacity - 1 - n) % kRingCapacity;
    if (ring_time_[i] <= target + kTimeEps) {
      index = i;  // scanning back from the newest, the first hit is "the newest one before delay"
      break;
    }
  }
  // Nothing old enough in the ring (just Reset, or delay exceeds the history length): fall back to the oldest one, no error.

  q = ring_q_[index];
  dq = ring_dq_[index];
  tau = ring_tau_[index];
}

void FeedbackDelay::Apply(double time, const Eigen::VectorXd& q, const Eigen::VectorXd& dq,
                          const Eigen::VectorXd& tau, Eigen::VectorXd& q_out,
                          Eigen::VectorXd& dq_out, Eigen::VectorXd& tau_out) {
  if (bypass()) {
    // Bypass: only copy, no numeric operations at all (guarantees bit-for-bit equality with the behavior before this change).
    q_out = q;
    dq_out = dq;
    tau_out = tau;
    return;
  }

  // First call, or dimensions changed (different joint count after model reload): restart the register.
  if (!started_ || held_q_.size() != q.size() || held_dq_.size() != dq.size() ||
      held_tau_.size() != tau.size()) {
    Reset(time, q, dq, tau);
  } else {
    const double dt = time - last_time_;
    if (dt < -kTimeEps) {
      // Time rewound (GUI Reset sets sim time back to 0, dragging the history timeline): clear and resample, otherwise
      // values left over from the previous run would be emitted.
      Reset(time, q, dq, tau);
    } else if (dt <= kTimeEps) {
      // Time did not advance (mj_forward every round while paused): write back the previous report value unchanged, don't advance the register,
      // and don't push a snapshot either -- calling repeatedly at the same moment would flood the history ring.
    } else {
      if (has_delay_) {
        PushSnapshot(time, q, dq, tau);
      }

      if (forward_count_ == 0 || dt < min_forward_dt_) {
        min_forward_dt_ = dt;
      }
      ++forward_count_;

      // All comparisons use kTimeEps: next_sample_time_ advances by accumulation, and last-digit errors accumulate to the 1e-17 level;
      // a bare >= comparison would occasionally judge a tick that "should have arrived" as not yet arrived (holding one tick too long).
      if (!has_hold_ || time + kTimeEps >= next_sample_time_) {
        if (has_delay_) {
          LookupDelayed(time, held_q_, held_dq_, held_tau_);
        } else {
          held_q_ = q;
          held_dq_ = dq;
          held_tau_ = tau;
        }
        if (has_hold_) {
          // The phase accumulates absolute times, keeping a continuous drift relative to the publish grid (reproducing the measured 10/15 ms mixed
          // intervals). If several periods are crossed (sim time advanced in a big step / publish tick realigned), sample only once and
          // reset the phase to now, to avoid consecutive catch-up samples.
          next_sample_time_ += hold_seconds_;
          if (time + kTimeEps >= next_sample_time_) {
            next_sample_time_ = time + hold_seconds_;
          }
        }
      }

      // Self-check: a hold not larger than the publish period means refreshing every tick, so the hold has no effect. Like ApplyTorqueDelay's
      // RK4 self-check, it is reported only once.
      if (has_hold_ && !hold_warned_ && forward_count_ >= 64 && min_forward_dt_ >= hold_seconds_) {
        std::printf(
            "WARN: errors.feedback_hold_ms=%.3f 不大于反馈发布周期 %.3f ms，采样保持不会生效"
            "（每次发布都会刷新）\n",
            hold_seconds_ * 1000.0, min_forward_dt_ * 1000.0);
        hold_warned_ = true;
      }
    }
  }

  q_out = held_q_;
  dq_out = held_dq_;
  tau_out = held_tau_;
  last_time_ = time;
}

//---------------------------------- SimErrorModel -------------------------------------------------

void SimErrorModel::Configure(const SimErrorOptions& options) {
  options_ = options;
  // seed == 0 means fully disabled: all injections take the early-exit branch and produce no numeric change at all (not even operations like "+0.0"
  // that would change the bit pattern of -0.0), guaranteeing bit-for-bit equality with the behavior before this change.
  enabled_ = options_.seed != 0;

  joint_errors_active_ =
      options_.joint_zero_offset_std_rad > 0.0 || !options_.joint_zero_offset_rad.empty() ||
      options_.joint_pos_noise_std_rad > 0.0 || options_.joint_vel_noise_std_rad_s > 0.0;
  imu_errors_active_ = options_.mount_std_deg > 0.0 || options_.gyro_bias_std_rad_s > 0.0 ||
                       options_.acc_bias_std_m_s2 > 0.0 || options_.gyro_noise_std_rad_s > 0.0 ||
                       options_.acc_noise_std_m_s2 > 0.0 || options_.att_bias_std_deg > 0.0 ||
                       options_.att_noise_std_deg > 0.0;
}

Eigen::Quaterniond SimErrorModel::DrawSmallRotation(double std_deg) {
  if (std_deg <= 0.0) {
    return Eigen::Quaterniond::Identity();
  }
  const double std_rad = std_deg * kDegToRad;
  const Eigen::Vector3d axis(normal_(rng_) * std_rad, normal_(rng_) * std_rad, normal_(rng_) * std_rad);
  const double angle = axis.norm();
  if (angle < 1e-12) {
    return Eigen::Quaterniond::Identity();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, axis / angle));
}

void SimErrorModel::Init(std::size_t joint_count, const std::vector<int>& motor_ids, double timestep,
                         unsigned int seed_index) {
  joint_count_ = joint_count;
  motor_ids_ = motor_ids;
  timestep_ = timestep;
  warning_.clear();
  noise_valid_ = false;
  check_time_valid_ = false;
  timestep_warned_ = false;

  if (!enabled_) {
    torque_delay_.Init(0, 0.0, 0);
    feedback_.Init(0.0, 0.0);
    command_delay_.Init(0, 0.0);
    return;
  }

  // The sampling order of constant errors is fixed (zero offset -> mounting angle -> gyro bias -> accel bias -> attitude error):
  // if the order changed it would no longer be the same "individual". For multiple robots, seed_seq mixes the robot index into the seed, so
  // the 6 robots all differ, and there are no collisions like seed*100+index would have when the robot count grows.
  std::seed_seq seq{options_.seed, seed_index};
  rng_.seed(seq);
  normal_.reset();

  joint_zero_offset_.assign(joint_count_, 0.0);
  if (!options_.joint_zero_offset_rad.empty()) {
    const std::size_t n = std::min(joint_count_, options_.joint_zero_offset_rad.size());
    std::copy_n(options_.joint_zero_offset_rad.begin(), n, joint_zero_offset_.begin());
  } else if (options_.joint_zero_offset_std_rad > 0.0) {
    for (double& offset : joint_zero_offset_) {
      offset = normal_(rng_) * options_.joint_zero_offset_std_rad;
    }
  }

  mount_quat_ = DrawSmallRotation(options_.mount_std_deg);
  for (int i = 0; i < 3; ++i) {
    gyro_bias_[i] = normal_(rng_) * options_.gyro_bias_std_rad_s;
    acc_bias_[i] = normal_(rng_) * options_.acc_bias_std_m_s2;
  }
  att_bias_quat_ = DrawSmallRotation(options_.att_bias_std_deg);

  joint_pos_noise_.assign(joint_count_, 0.0);
  joint_vel_noise_.assign(joint_count_, 0.0);

  // Delays only accept an integer number of sim steps: 3 ms on a model with dt=2 ms can only be rounded to 4 ms, so the actual
  // effective value is put into Summary() and can be seen directly in the startup log, avoiding the misjudgment "configured but no effect".
  if (options_.torque_delay_ms > 0.0 && timestep_ > 0.0) {
    const int steps = static_cast<int>(std::llround(options_.torque_delay_ms / 1000.0 / timestep_));
    torque_delay_.Init(steps, options_.drop_probability, options_.seed + seed_index);
    if (steps <= 0) {
      warning_ += "errors.torque_delay_ms 小于一个仿真步，延迟被取整为 0；";
    }
  } else {
    torque_delay_.Init(0, 0.0, 0);
    if (options_.torque_delay_ms > 0.0) {
      warning_ += "errors.torque_delay_ms > 0 但 m->opt.timestep 无效，延迟未生效；";
    }
  }
  if (options_.drop_probability > 0.0 && torque_delay_.bypass()) {
    warning_ += "errors.drop_probability 需要 torque_delay_ms > 0 才生效；";
  }

  // Feedback uplink: deterministic timing quantities, no random numbers needed; configured in seconds and effective directly. The relation between hold and the publish period
  // can only be observed at runtime (see the self-check in FeedbackDelay::Apply); no check is done here.
  feedback_.Init(options_.feedback_hold_ms / 1000.0, options_.feedback_delay_ms / 1000.0);

  // Command delay: also configured in seconds, **not rounded to sim steps** -- it acts on command frames, and commands arrive by time,
  // independent of timestep.
  command_delay_.Init(joint_count_, options_.command_delay_ms / 1000.0);
}

std::string SimErrorModel::Summary() const {
  if (!enabled_) {
    return "disabled (errors.seed = 0)";
  }
  std::ostringstream os;
  os << "seed=" << options_.seed << " joints=" << joint_count_;
  if (joint_errors_active_) {
    os << " joint(zero_offset_std=" << options_.joint_zero_offset_std_rad
       << " pos_noise=" << options_.joint_pos_noise_std_rad
       << " vel_noise=" << options_.joint_vel_noise_std_rad_s << ")";
  }
  if (imu_errors_active_) {
    os << " imu(mount=" << options_.mount_std_deg << "deg gyro_bias=" << options_.gyro_bias_std_rad_s
       << " gyro_noise=" << options_.gyro_noise_std_rad_s << " acc_bias=" << options_.acc_bias_std_m_s2
       << " acc_noise=" << options_.acc_noise_std_m_s2 << " att_bias=" << options_.att_bias_std_deg
       << "deg att_noise=" << options_.att_noise_std_deg << "deg)";
  }
  if (!command_delay_.bypass()) {
    os << " command_delay=" << options_.command_delay_ms << "ms(参考路径, 回路外)";
  }
  if (!torque_delay_.bypass()) {
    os << " torque_delay=" << torque_delay_.steps() << " steps(" << torque_delay_.steps() * timestep_ * 1000.0
       << "ms, 配置 " << options_.torque_delay_ms << "ms, drop=" << options_.drop_probability << ")";
  }
  if (!feedback_.bypass()) {
    os << " feedback(";
    if (feedback_.has_hold()) {
      os << "hold=" << feedback_.holdSeconds() * 1000.0 << "ms/" << 1.0 / feedback_.holdSeconds()
         << "Hz";
    }
    if (feedback_.has_hold() && feedback_.has_delay()) {
      os << " ";
    }
    if (feedback_.has_delay()) {
      os << "delay=" << feedback_.delaySeconds() * 1000.0 << "ms";
    }
    os << ", 只作用于发布值)";
  }
  return os.str();
}

void SimErrorModel::RefreshStepNoise(double time) {
  // Keyed by d->time: reuse directly when time hasn't changed -- within the same step PD and publishing read the same encoder
  // sample, and mj_forward every round while paused doesn't waste random numbers.
  if (noise_valid_ && time == noise_time_) {
    return;
  }
  noise_time_ = time;
  noise_valid_ = true;

  if (joint_errors_active_) {
    for (double& n : joint_pos_noise_) {
      n = normal_(rng_) * options_.joint_pos_noise_std_rad;
    }
    for (double& n : joint_vel_noise_) {
      n = normal_(rng_) * options_.joint_vel_noise_std_rad_s;
    }
  }
  if (imu_errors_active_) {
    for (int i = 0; i < 3; ++i) {
      gyro_noise_[i] = normal_(rng_) * options_.gyro_noise_std_rad_s;
      acc_noise_[i] = normal_(rng_) * options_.acc_noise_std_m_s2;
    }
    att_noise_quat_ = DrawSmallRotation(options_.att_noise_std_deg);
  }
}

void SimErrorModel::PerturbJoint(std::size_t i, double time, double& q, double& dq) {
  if (!enabled_ || !joint_errors_active_ || i >= joint_count_) {
    return;
  }
  RefreshStepNoise(time);
  q += joint_zero_offset_[i] + joint_pos_noise_[i];
  dq += joint_vel_noise_[i];
}

void SimErrorModel::PerturbImu(double time, double* quat_xyzw, double* gyro, Eigen::Vector3d& acc) {
  if (!enabled_ || !imu_errors_active_ || quat_xyzw == nullptr || gyro == nullptr) {
    return;
  }
  RefreshStepNoise(time);

  // The true gyro/accel values are both in the body frame; first rotate into the IMU frame with the mounting angle error, then add bias and white noise.
  const Eigen::Vector3d gyro_meas =
      mount_quat_ * Eigen::Vector3d(gyro[0], gyro[1], gyro[2]) + gyro_bias_ + gyro_noise_;
  gyro[0] = gyro_meas.x();
  gyro[1] = gyro_meas.y();
  gyro[2] = gyro_meas.z();

  acc = mount_quat_ * acc + acc_bias_ + acc_noise_;

  // Attitude: mounting angle, AHRS attitude estimate error and white noise are all right-multiplied (body frame); output (x,y,z,w).
  const Eigen::Vector4d raw(quat_xyzw[0], quat_xyzw[1], quat_xyzw[2], quat_xyzw[3]);
  Eigen::Quaterniond q_true(raw[3], raw[0], raw[1], raw[2]);
  if (q_true.norm() < 1.0e-9) {
    q_true = Eigen::Quaterniond::Identity();
  }
  Eigen::Quaterniond q_pub = q_true * mount_quat_ * att_bias_quat_ * att_noise_quat_;
  q_pub.normalize();
  quat_xyzw[0] = q_pub.x();
  quat_xyzw[1] = q_pub.y();
  quat_xyzw[2] = q_pub.z();
  quat_xyzw[3] = q_pub.w();
}

void SimErrorModel::ApplyTorqueDelay(mjData* data) {
  if (!enabled_ || torque_delay_.bypass() || data == nullptr || motor_ids_.empty()) {
    return;
  }

  // Self-check: delays are implemented as "an integer number of sim steps", which presumes exactly one control callback per mj_step.
  // The RK4 integrator triggers 4 per step, so the actual delay would become 4x the configured value; reported only once here.
  if (!timestep_warned_ && timestep_ > 0.0) {
    if (check_time_valid_) {
      const double dt = data->time - check_time_;
      if (dt > kTimeEps && std::abs(dt - timestep_) > 1e-6) {
        std::printf(
            "WARN: 控制步长 %.6f s 与模型 timestep %.6f s 不一致（积分器改成 RK4？），"
            "errors.torque_delay_ms 的实际延迟会被放大\n",
            dt, timestep_);
        timestep_warned_ = true;
      }
    }
    check_time_ = data->time;
    check_time_valid_ = true;
  }

  torque_delay_.Apply(motor_ids_.size(), motor_ids_.data(), data->ctrl, data->time);
}

void SimErrorModel::ApplyFeedbackDelay(double time, const Eigen::VectorXd& q,
                                       const Eigen::VectorXd& dq, const Eigen::VectorXd& tau,
                                       Eigen::VectorXd& q_out, Eigen::VectorXd& dq_out,
                                       Eigen::VectorXd& tau_out) {
  // When disabled there is no need to go through FeedbackDelay's branch: copy directly, keeping "zero config is bit-for-bit identical".
  if (!enabled_ || feedback_.bypass()) {
    q_out = q;
    dq_out = dq;
    tau_out = tau;
    return;
  }
  feedback_.Apply(time, q, dq, tau, q_out, dq_out, tau_out);
}

void SimErrorModel::ApplyCommandDelay(double time, const std::vector<SimJointCommand>& fresh,
                                      std::vector<SimJointCommand>& out) {
  // When disabled there is no need to go through CommandDelay's branch: copy directly, keeping "zero config is bit-for-bit identical".
  if (!enabled_ || command_delay_.bypass()) {
    out = fresh;
    return;
  }
  command_delay_.Apply(time, fresh, out);
}

double SimErrorModel::jointZeroOffset(std::size_t i) const {
  return i < joint_zero_offset_.size() ? joint_zero_offset_[i] : 0.0;
}

}  // namespace sim_common
