// Lower-controller mapping (no ROS): ControlCommand (desired wheel angles and
// acceleration from snu_taxi_actuation) -> ActuatorCommand (wheel angle
// targets + throttle / brake / hand_brake) for carla_control_adapter.
//
// Longitudinal: inverse of a measured pedal map (speed x pedal -> steady
// acceleration), float32 arithmetic step by step:
//   a  = clampf(accel, -a_max, a_max)    (clampf(v, lo, hi) = max(lo, min(hi, v)))
//   a0 = the throttle-0 (coast) column at the current speed v (rows linear in
//        v, clamped to the grid ends)
//   a > a0 + control_accel_deadband : throttle = the inverse of the throttle
//        row at a (last segment extended, clamped to control_throttle_max)
//   a < a0 - max(control_accel_deadband, control_brake_deadband) : brake = the
//        inverse of (0, a0), (brake_i, brake row) (clamped to control_brake_max)
//   otherwise: throttle = brake = 0 (coasting between the bands)
// Speed unknown (no odometry yet): throttle 0, brake = control_stop_hold_brake
//   (control_brake_max when the stop hold is off) - the car is held, not driven
//   on a guess.
// Stop hold (control_stop_hold_brake > 0): v_target < 0.05 and v < 0.5 (or v
//   unknown): throttle = 0, brake = max(brake, control_stop_hold_brake). A car
//   does not stop inside the brake dead band by itself.
// hand_brake = false while driving.
//
// Stop command (stop_request): throttle 0, brake 1 (whatever
// control_brake_max), hand_brake = the command's, steering = the command's.
// Steering: the wheel angle targets [rad, left +] pass through; the adapter
// normalises and limits them.
// v = sqrt(vx^2 + vy^2) of the /localization/<ego>/odometry body twist.
//
// Invalid input:
//   * a drive command with non-finite accel / steering is dropped (nullopt);
//     the adapter watchdog brakes if it persists. A stop command always stops
//     (non-finite steering becomes 0).
//   * sanitize_params() rejects non-finite values, a_max <= 0 and a malformed
//     pedal map table (std::invalid_argument): the node does not start.
#pragma once

#include <optional>
#include <utility>
#include <vector>

namespace snu_taxi_lower_controller {

  // stop hold: v_target below this and speed below that
  inline constexpr float STOP_HOLD_TARGET_MAX = 0.05f;
  inline constexpr float STOP_HOLD_SPEED_MAX = 0.5f;

  // nearest float32 (a (float) cast); out-of-range finite values become +-inf
  float f32(double value);

  // max(lower, min(upper, value)) in float32
  float clampf(float value, float lower, float upper);

  // std::sqrt(vx*vx + vy*vy) on (float) twist.linear.x / y
  float speed_from_twist(double vx, double vy);

  // Longitudinal parameters. Scalar defaults = the zoox runtime values (chain
  // a_max, pedal_map_zoox.yaml); the launch passes all of them explicitly.
  // The pedal map table has no default: the node needs the launch's table.
  struct PedalMapParams {
    double a_max = 8.0;  // [m/s^2] chain |accel| clamp
    double control_accel_deadband = 0.01;  // [m/s^2]
    double control_throttle_max = 0.75;
    double control_brake_max = 0.6;
    // the smallest measured zoox brake (0.02) already decelerates 0.16-0.23
    // m/s^2 beyond coasting, so the deceleration threshold itself is used
    double control_brake_deadband = 0.05;  // [m/s^2]
    // smallest brake giving >= g sin(atan 0.2) = 1.92 m/s^2 (holds on a 20 %
    // grade, UN R13-H): zoox brake table 1.5 m/s row, 0.18 -> 1.96 m/s^2
    double control_stop_hold_brake = 0.18;
    // Measured pedal map: speeds ascending [m/s], throttle ascending with
    // [0] = 0 (coast), brake ascending > 0, the acceleration tables
    // speeds x pedal, row-major [m/s^2].
    std::vector<double> pedal_map_speeds;
    std::vector<double> pedal_map_throttle;
    std::vector<double> pedal_map_throttle_accel;
    std::vector<double> pedal_map_brake;
    std::vector<double> pedal_map_brake_accel;
  };

  // Load-time checks and clamps ((float) cast + max / clamp); the result holds
  // float32 values. Throws std::invalid_argument on a non-finite value (as
  // float32), a_max <= 0 or a malformed pedal map table.
  PedalMapParams sanitize_params(const PedalMapParams& params);

  // drive command accel -> (throttle, brake); params = sanitize_params()
  // result. v_target is used for the stop hold only (nullopt = unknown -> no
  // stop hold).
  std::pair<float, float> accel_to_pedals(
    double accel, const PedalMapParams& params,
    std::optional<double> current_speed,
    std::optional<double> v_target = std::nullopt);

  struct ActuatorSetpoint {
    double delta_f;  // [rad] front wheel angle target, left +
    double delta_r;  // [rad] rear wheel angle target, left +
    double throttle;  // [0, 1]
    double brake;  // [0, 1]
    bool hand_brake;
  };

  // ControlCommand -> ActuatorSetpoint; nullopt = drop the command.
  std::optional<ActuatorSetpoint> map_command(
    double delta_f, double delta_r, double accel, bool stop_request,
    bool hand_brake, std::optional<double> current_speed,
    const PedalMapParams& params,
    std::optional<double> v_target = std::nullopt);

}  // namespace snu_taxi_lower_controller
