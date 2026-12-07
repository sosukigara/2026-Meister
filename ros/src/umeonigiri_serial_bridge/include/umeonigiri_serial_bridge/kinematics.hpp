#pragma once

#include <array>
#include <cstdint>

#include "umeonigiri_serial_bridge/frames.hpp"

namespace umeonigiri_serial_bridge {

struct TwistKinematics {
  double wheelbase_m = 0.6075;       // [m] front-to-rear steerable axle distance (CAD: 607.5 mm)
  double track_width_m = 0.3425;     // [m] track width (CAD: 342.5 mm, y = ±0.1713 m)
  double max_linear_vel_mps = 0.396;
  double max_steering_deg = 30.0;
  bool steer_invert = false;
  bool drive_invert = false;
  bool use_4ws_ackermann = false;    // Counter-phase 4WS Ackermann + 6W differential speeds
};

struct ActuatorCommand {
  int16_t steering_tenths = 0;   // [0.1 deg], + = left turn
  int16_t velocity_permille = 0; // [permille], + = forward
};

/// Per-wheel commands ordered [FL, FR, ML, MR, RL, RR].
struct SixWheelCommand {
  SteeringArray steering_tenths{};
  VelocityArray velocity_permille{};
};

/// Linear speed threshold [m/s] below which robot is treated as stationary.
constexpr double kEpsilonVx = 0.01;

ActuatorCommand TwistToActuators(double vx, double wz, const TwistKinematics& kin);

/// Convert Twist (vx, wz) to 6W 4WS Ackermann steering and differential wheel speeds.
SixWheelCommand TwistToSixWheelActuators(double vx, double wz, const TwistKinematics& kin);

}  // namespace umeonigiri_serial_bridge
