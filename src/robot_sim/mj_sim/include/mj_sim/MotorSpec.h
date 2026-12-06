#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace motor_spec {

// Motor physical spec, describing the TN curve (torque-speed curve) parameters of a single motor.
//
// The TN curve divides the motor's operating range into three segments:
//   1. |ω| ≤ v1 -> full torque available (constant-torque region)
//   2. v1 < |ω| ≤ v2 -> torque decreases linearly to 0 (constant-power transition region)
//   3. |ω| > v2 -> torque is 0 (speed-limit region)
//
// drive_coef / brake_coef distinguish the torque capability in the two operating conditions:
//   - driving (torque and velocity in the same direction): back-EMF weakens the available torque, smaller coefficient
//   - braking (torque and velocity in opposite directions): back-EMF assists, full maximum torque capability
struct MotorSpec {
    double v1;              // critical speed (rad/s) at which max torque starts to decay, corresponding to the max_torque point
    double v2;              // speed intercept (rad/s) at which torque drops to zero
    double max_torque;      // peak torque (Nm), symmetric absolute value; also used as the actuator torque command limit
    double drive_coef;      // drive coefficient (torque and velocity in the same direction, motor outputs mechanical work)
    double brake_coef;      // brake coefficient (torque and velocity opposite, motor is back-driven/generating)
    const char* name;       // motor model identifier
};

// Compute the maximum allowed torque magnitude at the current speed from the TN curve.
//
// current_speed  — current joint speed (rad/s)
// required_torque — demanded joint torque (Nm), used to determine the driving/braking condition
// return value — upper torque limit allowed at the current speed (positive); the lower limit is -return value
inline double computeTorqueLimit(const MotorSpec& spec,
                                 double current_speed,
                                 double required_torque) {
    const double abs_speed = std::fabs(current_speed);

    // Torque and velocity in the same direction -> driving condition, torque capability weakened by back-EMF
    // Torque and velocity in opposite directions -> braking condition, full maximum torque capability
    const bool is_driving = (required_torque > 0.0 && current_speed > 0.0) ||
                            (required_torque < 0.0 && current_speed < 0.0);
    const double coef = is_driving ? spec.drive_coef : spec.brake_coef;

    if (abs_speed > spec.v2) {
        // Segment 3: beyond speed v2, torque drops to 0
        return 0.0;
    } else if (abs_speed > spec.v1) {
        // Segment 2: constant-power transition region, torque decreases linearly from max_torque to 0
        return spec.max_torque * coef * (spec.v2 - abs_speed) / (spec.v2 - spec.v1);
    } else {
        // Segment 1: constant-torque region, full torque available
        return spec.max_torque * coef;
    }
}

// Apply the TN curve physical limit to the demanded torque.
inline double clampTorque(const MotorSpec& spec,
                          double current_speed,
                          double required_torque) {
    const double limit = computeTorqueLimit(spec, current_speed, required_torque);
    return std::clamp(required_torque, -limit, limit);
}

// ============================================================
//  Predefined motor types
// ============================================================

// --- Common parameters ---
// Torque coefficient in the driving condition (torque and velocity in the same direction, back-EMF weakens torque)
constexpr double kDefaultDriveCoef = 0.92;
// Torque coefficient in the braking condition (torque and velocity opposite, full maximum torque)
constexpr double kDefaultBrakeCoef = 1.0;

// --- encos robot motor models ---

// encos4310: arm joints 1-5
// TN curve: w = (-2.4156 * T + 173.22) / 60 * 2 * pi
//   v1 (T=36 Nm): w = 9.03 rad/s
//   v2 (T=0 Nm):  w = 18.14 rad/s
inline constexpr MotorSpec kMotorEncos4310 = {
    9.03,                 // v1 — speed at which 36 Nm starts to decay
    18.14,                // v2 — speed intercept at which torque drops to 0
    36.0,                 // max_torque (Nm)
    kDefaultDriveCoef,
    kDefaultBrakeCoef,
    "encos4310"
};

// encos4310 parallel: ankle pitch joint
inline constexpr MotorSpec kMotorEncos4310ParallelPitch = {
    4.51,                 // v1
    9.07,                // v2
    72.0,                 // max_torque (Nm) — two motors in parallel
    kDefaultDriveCoef,
    kDefaultBrakeCoef,
    "encos4310_parallel"
};

// encos6416: waist yaw, thigh roll/yaw joints
// TN curve: w = (-0.6681 * T + 108.75) / 60 * 2 * pi
//   v1 (T=120 Nm): w = 2.99 rad/s
//   v2 (T=0 Nm):   w = 11.39 rad/s
inline constexpr MotorSpec kMotorEncos6416 = {
    2.99,
    11.39,
    120.0,
    kDefaultDriveCoef,
    kDefaultBrakeCoef,
    "encos6416"
};

// encos8116: thigh pitch, knee joints
// TN curve: w = (-0.612 * T + 141.48) / 60 * 2 * pi
//   v1 (T=113 Nm): w = 7.57 rad/s
//   v2 (T=0 Nm):   w = 14.82 rad/s
inline constexpr MotorSpec kMotorEncos8116 = {
    7.57,
    14.82,
    113.0,
    kDefaultDriveCoef,
    kDefaultBrakeCoef,
    "encos8116"
};

// encos2806: head joints, wrist end joints (arm 6-7)
// TN curve: w = (-18.879 * T + 230.336) / 60 * 2 * pi
//   v1 (T=12 Nm): w = 0.40 rad/s
//   v2 (T=0 Nm):  w = 24.12 rad/s
inline constexpr MotorSpec kMotorEncos2806 = {
    0.40,
    24.12,
    12.0,
    kDefaultDriveCoef,
    kDefaultBrakeCoef,
    "encos2806"
};

// --- tienkung robot motor models ---

// tienkungHRA58P: arm joints 1-5
inline constexpr MotorSpec kMotorTienKungHRA58P = {
    8.90,                 // v1 — speed at which 25 Nm starts to decay
    25.65,                // v2 — speed intercept at which torque drops to 0
    25.0,                 // max_torque (Nm)
    kDefaultDriveCoef,
    kDefaultBrakeCoef,
    "tienkungHRA58P"
};

// tienkungHRA58P parallel: ankle pitch joint
inline constexpr MotorSpec kMotorTienKungHRA58PParallelPitch = {
    4.45,                 // v1
    12.82,                // v2
    50.0,                 // max_torque (Nm) — two motors in parallel
    kDefaultDriveCoef,
    kDefaultBrakeCoef,
    "tienkungHRA58P_parallel"
};

// tienkungHRA58P: waist yaw, thigh joints 1-4
inline constexpr MotorSpec kMotorTienKungHRA88P = {
    4.71,
    20.94,
    140.0,
    kDefaultDriveCoef,
    kDefaultBrakeCoef,
    "tienkungHRA88P"
};

// --- Unlimited motor: for sim scenarios where no motor limit is specified ---
// v1=inf, v2=inf ensures torque never decays at any speed; max_torque=inf also disables the command limit
inline constexpr MotorSpec kMotorUnlimited = {
    std::numeric_limits<double>::max(),   // v1
    std::numeric_limits<double>::max(),   // v2
    std::numeric_limits<double>::max(),   // max_torque
    1.0,
    1.0,
    "Unlimited"
};

}  // namespace motor_spec
