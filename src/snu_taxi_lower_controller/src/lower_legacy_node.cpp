// lower_legacy - lower controller (node name lower_controller): wheel angle
// targets pass through, acceleration -> throttle / brake by the inverse of the
// measured pedal map (lower_mapping.hpp).
//
// Place in the control chain:
//   planner -> /planning/<ego>/command (accel, curvature) -> snu_taxi_actuation
//   -> /control/<ego>/command (ControlCommand) -> [this node]
//   -> /control/<ego>/actuator (ActuatorCommand) -> carla_control_adapter
//   -> /carla/<ego>/vehicle_control_cmd
//
// One ActuatorCommand per ControlCommand (event driven, in the callback);
// header (stamp included) copied. No command, no output: the safety stop is
// the adapter watchdog's job. Another lower controller can replace this one:
// lower_controller:=none + the same topics.
//
// Mapping:
//   * steering: wheel angle targets [rad, left +] pass through
//   * longitudinal: accel -> pedal map inverse at the current speed, dead
//     bands, stop hold; throttle 0 + hold brake until the first odometry
//   * stop_request: throttle 0, brake 1, hand_brake = the command's
//
// Subscribe
//   command_topic   /control/<ego>/command        ControlCommand
//                   (reliable, depth 10)
//   odometry_topic  /localization/<ego>/odometry  Odometry (SensorDataQoS)
//                   -> v = sqrt(vx^2 + vy^2) for the pedal map row
// Publish
//   actuator_topic  /control/<ego>/actuator       ActuatorCommand
//                   (reliable, depth 10)
//
// Parameters (scalar defaults = the zoox runtime values; the launch passes
// every value and the pedal map table of pedal_map:=<file>)
//   ego_role_name            ego_vehicle
//   a_max                    8.0   [m/s^2] chain |accel| clamp
//   control_accel_deadband   0.01  [m/s^2] throttle only past coast + this
//   control_brake_deadband   0.05  [m/s^2] brake only past coast - this
//                                  (coast in between)
//   control_throttle_max     0.75
//   control_brake_max        0.6   (stop_request still brakes 1.0)
//   control_stop_hold_brake  0.18  min brake while the target speed is ~0
//                                  and slow (0 = off)
//   control_pedal_map_speeds / _throttle / _throttle_accel / _brake /
//   _brake_accel             (required) measured pedal map table
//   command_topic / actuator_topic / odometry_topic
//                            ""    = default topic of ego_role_name
#include <snu_taxi_control_msgs/msg/actuator_command.hpp>
#include <snu_taxi_control_msgs/msg/control_command.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "snu_taxi_lower_controller/lower_mapping.hpp"

namespace {

  using snu_taxi_control_msgs::msg::ActuatorCommand;
  using snu_taxi_control_msgs::msg::ControlCommand;
  using snu_taxi_lower_controller::PedalMapParams;
  using nav_msgs::msg::Odometry;

  std::string trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
      return "";
    }
    return s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
  }

  class LowerController: public rclcpp::Node {
  public:
    LowerController(): rclcpp::Node("lower_controller") {
      std::string ego =
        trim(declare_parameter<std::string>("ego_role_name", "ego_vehicle"));
      if (ego.empty()) {
        ego = "ego_vehicle";
      }
      const std::string command_topic =
        topic_param("command_topic", "/control/" + ego + "/command");
      const std::string actuator_topic =
        topic_param("actuator_topic", "/control/" + ego + "/actuator");
      const std::string odometry_topic =
        topic_param("odometry_topic", "/localization/" + ego + "/odometry");

      const PedalMapParams d;
      PedalMapParams raw;
      raw.a_max = num("a_max", d.a_max);
      raw.control_accel_deadband =
        num("control_accel_deadband", d.control_accel_deadband);
      raw.control_throttle_max =
        num("control_throttle_max", d.control_throttle_max);
      raw.control_brake_max = num("control_brake_max", d.control_brake_max);
      raw.control_brake_deadband =
        num("control_brake_deadband", d.control_brake_deadband);
      raw.control_stop_hold_brake =
        num("control_stop_hold_brake", d.control_stop_hold_brake);
      raw.pedal_map_speeds = declare_parameter<std::vector<double>>(
        "control_pedal_map_speeds", d.pedal_map_speeds);
      raw.pedal_map_throttle = declare_parameter<std::vector<double>>(
        "control_pedal_map_throttle", d.pedal_map_throttle);
      raw.pedal_map_throttle_accel = declare_parameter<std::vector<double>>(
        "control_pedal_map_throttle_accel", d.pedal_map_throttle_accel);
      raw.pedal_map_brake = declare_parameter<std::vector<double>>(
        "control_pedal_map_brake", d.pedal_map_brake);
      raw.pedal_map_brake_accel = declare_parameter<std::vector<double>>(
        "control_pedal_map_brake_accel", d.pedal_map_brake_accel);
      params_ = snu_taxi_lower_controller::sanitize_params(raw);

      // command QoS (interface contract): reliable, volatile, depth 10
      const auto command_qos =
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
      pub_ = create_publisher<ActuatorCommand>(actuator_topic, command_qos);
      cmd_sub_ = create_subscription<ControlCommand>(
        command_topic, command_qos,
        [this](ControlCommand::ConstSharedPtr m) { on_command(*m); });
      odom_sub_ = create_subscription<Odometry>(
        odometry_topic, rclcpp::SensorDataQoS(),
        [this](Odometry::ConstSharedPtr m) { on_odometry(*m); });

      const auto& p = params_;
      RCLCPP_INFO(
        get_logger(),
        "ready: %s -> %s (event-driven), speed from %s; a_max %g m/s^2, "
        "pedal map %zu speeds x %zu throttle / %zu brake values, deadband "
        "%g / brake band %g, throttle max %g, brake max %g, stop hold brake %g",
        command_topic.c_str(), actuator_topic.c_str(), odometry_topic.c_str(),
        p.a_max, p.pedal_map_speeds.size(), p.pedal_map_throttle.size(),
        p.pedal_map_brake.size(), p.control_accel_deadband,
        p.control_brake_deadband, p.control_throttle_max, p.control_brake_max,
        p.control_stop_hold_brake);
    }

  private:
    // ── parameters ────────────────────────────────────────────────────────
    double num(const std::string& name, double def) {
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.dynamic_typing = true;  // an integer from launch / yaml is fine
      const auto value =
        declare_parameter(name, rclcpp::ParameterValue(def), desc);
      double out;
      if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        out = value.get<double>();
      } else if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        out = static_cast<double>(value.get<int64_t>());
      } else {
        throw std::invalid_argument(
          "parameter '" + name + "' must be a number (got " +
          rclcpp::to_string(value) + ")");
      }
      if (!std::isfinite(out)) {
        throw std::invalid_argument(
          "parameter '" + name + "' must be finite (got " +
          rclcpp::to_string(value) + ")");
      }
      return out;
    }

    std::string topic_param(const std::string& name, const std::string& def) {
      const std::string val = trim(declare_parameter<std::string>(name, ""));
      return val.empty() ? def : val;
    }

    // ── callbacks ─────────────────────────────────────────────────────────
    void on_odometry(const Odometry& msg) {
      // planar speed of the body twist (float32)
      const float v = snu_taxi_lower_controller::speed_from_twist(
        msg.twist.twist.linear.x, msg.twist.twist.linear.y);
      speed_ = std::isfinite(v) ? std::optional<double>(v) : std::nullopt;
    }

    void on_command(const ControlCommand& msg) {
      const auto setpoint = snu_taxi_lower_controller::map_command(
        msg.delta_f, msg.delta_r, msg.accel, msg.stop_request, msg.hand_brake,
        speed_, params_, msg.v_target);
      if (!setpoint) {
        ++n_dropped_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "dropped a non-finite command (delta_f %g, delta_r %g, accel %g; %d "
          "so far) — "
          "the adapter watchdog brakes if this persists",
          msg.delta_f, msg.delta_r, msg.accel, n_dropped_);
        return;
      }

      ActuatorCommand out;
      out.header = msg.header;
      out.delta_f = setpoint->delta_f;
      out.delta_r = setpoint->delta_r;
      out.throttle = setpoint->throttle;
      out.brake = setpoint->brake;
      out.hand_brake = setpoint->hand_brake;
      pub_->publish(out);

      if (n_cmd_ == 0) {
        if (speed_) {
          RCLCPP_INFO(
            get_logger(), "first control command mapped (speed %.2f m/s)",
            *speed_);
        } else {
          RCLCPP_INFO(
            get_logger(),
            "first control command mapped (speed unknown yet: brake hold "
            "until the first odometry)");
        }
      }
      ++n_cmd_;
    }

    PedalMapParams params_;
    std::optional<double> speed_;  // [m/s] nullopt until the first odometry
    long n_cmd_ = 0;
    int n_dropped_ = 0;

    rclcpp::Publisher<ActuatorCommand>::SharedPtr pub_;
    rclcpp::Subscription<ControlCommand>::SharedPtr cmd_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  };

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<LowerController> node;
  try {
    node = std::make_shared<LowerController>();
  } catch (const std::exception& exc) {
    std::fprintf(
      stderr, "[lower_controller] invalid parameter: %s\n", exc.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
