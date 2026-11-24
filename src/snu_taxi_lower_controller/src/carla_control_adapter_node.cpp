// carla_control_adapter - last stage of the control chain (node name
// carla_control_adapter): ActuatorCommand -> CARLA vehicle command, with a
// command watchdog and a wheel-speed safety latch. Pure ROS (no CARLA
// PythonAPI); the only writer of /carla/<ego>/vehicle_control_cmd. Mapping,
// watchdog and speed safety: carla_adapter.hpp (this file only moves messages
// and runs the timers).
//
// QoS: command publisher reliable / volatile / depth 10; wheel_odometry
// subscription like the bridge publisher (ros_compatibility
// QoSProfile(depth=10) = reliable, volatile, depth 10); est odometry is
// published best effort -> SensorDataQoS.
//
// Parameters (AdapterParams in carla_adapter.hpp for the meaning; vehicle
// defaults = the zoox values the launch passes)
//   ego_role_name            ego_vehicle
//   delta_f_max_deg          30.0  front wheel angle at CARLA steer = +-1
//                                  (launch: vehicle_delta_f_max_deg)
//   delta_r_max_deg          30.0  rear (launch: vehicle_delta_r_max_deg;
//                                  0 = rear steering off)
//   watchdog_timeout_s       0.3   [s, sim]
//   watchdog_rate_hz         20.0  [Hz, sim]
//   summary_period_s         10.0  [s, sim] status summary log (0 = off)
//   speed_safety_enable      true  speed safety (false = no est
//                                  subscription either)
//   v_max                    8.33  [m/s] launch: the chain v_max
//   overspeed_margin_mps     0.5   [m/s]
//   overspeed_hold_s         0.3   [s, sim]
//   speed_mismatch_mps       1.0   [m/s]
//   mismatch_hold_s          1.0   [s, sim]
//   est_timeout_s            1.0   [s, sim] est stamp age
//   est_stale_min_speed_mps  0.3   [m/s]
//   safety_clear_s           2.0   [s, sim] clear time before release
//   localization_fault_latch true  est mismatch / stale hold until restart
//   actuator_topic / vehicle_control_topic / wheel_odometry_topic /
//   est_odometry_topic       ""    = default topic of ego_role_name
#include <carla_msgs/msg/carla_ego_vehicle_control.hpp>
#include <carla_msgs/msg/carla_wheel_odometry.hpp>
#include <snu_taxi_control_msgs/msg/actuator_command.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "snu_taxi_lower_controller/carla_adapter.hpp"

namespace {

  using carla_msgs::msg::CarlaEgoVehicleControl;
  using carla_msgs::msg::CarlaWheelOdometry;
  using snu_taxi_control_msgs::msg::ActuatorCommand;
  using snu_taxi_lower_controller::AdapterCore;
  using snu_taxi_lower_controller::AdapterParams;
  using snu_taxi_lower_controller::CarlaControl;
  using snu_taxi_lower_controller::LogLevel;
  using nav_msgs::msg::Odometry;

  std::string trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
      return "";
    }
    return s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
  }

  class CarlaControlAdapter: public rclcpp::Node {
  public:
    CarlaControlAdapter(): rclcpp::Node("carla_control_adapter") {
      std::string ego =
        trim(declare_parameter<std::string>("ego_role_name", "ego_vehicle"));
      if (ego.empty()) {
        ego = "ego_vehicle";
      }
      const std::string actuator_topic =
        topic_param("actuator_topic", "/control/" + ego + "/actuator");
      const std::string control_topic = topic_param(
        "vehicle_control_topic", "/carla/" + ego + "/vehicle_control_cmd");
      const std::string wheel_topic = topic_param(
        "wheel_odometry_topic", "/carla/" + ego + "/wheel_odometry");
      const std::string est_topic =
        topic_param("est_odometry_topic", "/localization/" + ego + "/odometry");

      AdapterParams p;
      p.delta_f_max_deg = num("delta_f_max_deg", p.delta_f_max_deg);
      p.delta_r_max_deg = num("delta_r_max_deg", p.delta_r_max_deg);
      p.watchdog_timeout_s = num("watchdog_timeout_s", p.watchdog_timeout_s);
      p.watchdog_rate_hz = num("watchdog_rate_hz", p.watchdog_rate_hz);
      p.summary_period_s = num("summary_period_s", p.summary_period_s);
      p.speed_safety_enable =
        flag("speed_safety_enable", p.speed_safety_enable);
      p.v_max = num("v_max", p.v_max);
      p.overspeed_margin_mps =
        num("overspeed_margin_mps", p.overspeed_margin_mps);
      p.overspeed_hold_s = num("overspeed_hold_s", p.overspeed_hold_s);
      p.speed_mismatch_mps = num("speed_mismatch_mps", p.speed_mismatch_mps);
      p.mismatch_hold_s = num("mismatch_hold_s", p.mismatch_hold_s);
      p.est_timeout_s = num("est_timeout_s", p.est_timeout_s);
      p.est_stale_min_speed_mps =
        num("est_stale_min_speed_mps", p.est_stale_min_speed_mps);
      p.safety_clear_s = num("safety_clear_s", p.safety_clear_s);
      p.localization_fault_latch =
        flag("localization_fault_latch", p.localization_fault_latch);
      const bool use_sim_time = get_parameter("use_sim_time").as_bool();
      core_ = std::make_unique<AdapterCore>(p, use_sim_time);

      // command QoS (interface contract) = the bridge wheel_odometry
      // publisher's
      const auto reliable =
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
      control_pub_ =
        create_publisher<CarlaEgoVehicleControl>(control_topic, reliable);
      actuator_sub_ = create_subscription<ActuatorCommand>(
        actuator_topic, reliable,
        [this](ActuatorCommand::ConstSharedPtr m) { on_actuator(*m); });
      wheel_sub_ = create_subscription<CarlaWheelOdometry>(
        wheel_topic, reliable,
        [this](CarlaWheelOdometry::ConstSharedPtr m) { on_wheel(*m); });
      if (core_->safety_enabled()) {
        // est odometry is best effort (a reliable subscription gets nothing)
        est_sub_ = create_subscription<Odometry>(
          est_topic, rclcpp::SensorDataQoS(),
          [this](Odometry::ConstSharedPtr m) { on_est(*m); });
      }
      const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / core_->rate_hz()));
      // node clock: sim timer with use_sim_time (stops with /clock — then CARLA
      // is stopped too and the last command cannot move the car)
      timer_ = rclcpp::create_timer(
        this, get_clock(), period, [this]() { on_timer(); });
      // no sim timer before the first /clock -> a steady timer sends the
      // before-first-command hold until then (cancels itself)
      if (use_sim_time) {
        preclock_timer_ =
          create_wall_timer(period, [this]() { on_preclock_timer(); });
      }
      RCLCPP_INFO(
        get_logger(), "ready: %s -> %s; wheel speed from %s; %s",
        actuator_topic.c_str(), control_topic.c_str(), wheel_topic.c_str(),
        core_->describe(est_topic).c_str());
    }

    // shutdown: brake + hand_brake (CARLA keeps it), best effort
    void publish_shutdown_brake() {
      publish(core_->shutdown_brake(), get_clock()->now());
      // reliable: wait a little until the bridge has it (returns at once
      // without subscribers)
      control_pub_->wait_for_all_acked(std::chrono::milliseconds(500));
    }

  private:
    // ── parameters ────────────────────────────────────────────────────────
    rclcpp::ParameterValue declare_dynamic(
      const std::string& name, rclcpp::ParameterValue def) {
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.dynamic_typing = true;  // an integer from launch / yaml is fine
      return declare_parameter(name, def, desc);
    }

    double num(const std::string& name, double def) {
      const auto value = declare_dynamic(name, rclcpp::ParameterValue(def));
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

    bool flag(const std::string& name, bool def) {
      const auto value = declare_dynamic(name, rclcpp::ParameterValue(def));
      if (value.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        throw std::invalid_argument(
          "parameter '" + name + "' must be true or false (got " +
          rclcpp::to_string(value) + ")");
      }
      return value.get<bool>();
    }

    std::string topic_param(const std::string& name, const std::string& def) {
      const std::string val = trim(declare_parameter<std::string>(name, ""));
      return val.empty() ? def : val;
    }

    // ── helpers ───────────────────────────────────────────────────────────
    // node clock [s]; nullopt before the first /clock (use_sim_time,
    // now() == 0)
    std::optional<double> now_s() {
      return snu_taxi_lower_controller::clock_seconds(
        get_clock()->now().nanoseconds());
    }

    void publish(
      const CarlaControl& ctrl, const builtin_interfaces::msg::Time& stamp) {
      CarlaEgoVehicleControl msg;
      msg.header.stamp = stamp;
      msg.throttle = static_cast<float>(ctrl.throttle);
      msg.steer = static_cast<float>(ctrl.steer);
      msg.rear_steer = static_cast<float>(ctrl.rear_steer);
      msg.brake = static_cast<float>(ctrl.brake);
      msg.hand_brake = ctrl.hand_brake;
      msg.reverse = false;
      msg.gear = 1;
      msg.manual_gear_shift = false;
      control_pub_->publish(msg);
    }

    void flush_logs() {
      for (const auto& rec : core_->take_logs()) {
        if (rec.throttle_s > 0.0) {
          // at most once per throttle_s per key (steady clock)
          const auto t = std::chrono::steady_clock::now();
          const auto it = throttle_.find(rec.key);
          if (
            it != throttle_.end() &&
            std::chrono::duration<double>(t - it->second).count() <
              rec.throttle_s) {
            continue;
          }
          throttle_[rec.key] = t;
        }
        switch (rec.level) {
        case LogLevel::INFO:
          RCLCPP_INFO(get_logger(), "%s", rec.text.c_str());
          break;
        case LogLevel::WARN:
          RCLCPP_WARN(get_logger(), "%s", rec.text.c_str());
          break;
        case LogLevel::ERROR:
          RCLCPP_ERROR(get_logger(), "%s", rec.text.c_str());
          break;
        }
      }
    }

    // ── callbacks ─────────────────────────────────────────────────────────
    void on_actuator(const ActuatorCommand& msg) {
      const auto ctrl = core_->on_actuator(
        msg.delta_f, msg.delta_r, msg.throttle, msg.brake, msg.hand_brake,
        now_s());
      if (ctrl) {
        publish(*ctrl, msg.header.stamp);
      }
      flush_logs();
    }

    void on_preclock_timer() {
      const auto result = core_->on_preclock_timer(now_s());
      if (result.cancel && preclock_timer_) {
        preclock_timer_->cancel();
      }
      if (result.control) {
        publish(*result.control, get_clock()->now());
      }
      flush_logs();
    }

    void on_timer() {
      const auto ctrl = core_->on_timer(now_s());
      if (ctrl) {
        publish(*ctrl, get_clock()->now());
      }
      flush_logs();
    }

    void on_wheel(const CarlaWheelOdometry& msg) {
      const auto ctrl =
        core_->on_wheel_odometry(msg.wheel_omega, msg.wheel_radius, now_s());
      if (ctrl) {
        publish(*ctrl, get_clock()->now());
      }
      flush_logs();
    }

    void on_est(const Odometry& msg) {
      const auto& lin = msg.twist.twist.linear;
      core_->on_est_odometry(
        lin.x, lin.y, msg.header.stamp.sec, msg.header.stamp.nanosec, now_s());
      flush_logs();
    }

    std::unique_ptr<AdapterCore> core_;
    std::map<std::string, std::chrono::steady_clock::time_point> throttle_;

    rclcpp::Publisher<CarlaEgoVehicleControl>::SharedPtr control_pub_;
    rclcpp::Subscription<ActuatorCommand>::SharedPtr actuator_sub_;
    rclcpp::Subscription<CarlaWheelOdometry>::SharedPtr wheel_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr est_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr preclock_timer_;
  };

  std::atomic<bool> g_stop {false};
  void on_signal(int) {
    g_stop = true;
  }

}  // namespace

int main(int argc, char** argv) {
  // Own SIGINT / SIGTERM handling: the default handler takes the context down
  // first, then the shutdown brake cannot go out.
  rclcpp::init(
    argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::shared_ptr<CarlaControlAdapter> node;
  try {
    node = std::make_shared<CarlaControlAdapter>();
  } catch (const std::exception& exc) {
    std::fprintf(
      stderr, "[carla_control_adapter] invalid parameter: %s\n", exc.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  // short timeout so a signal is seen soon (also without /clock)
  while (!g_stop && rclcpp::ok()) {
    exec.spin_once(std::chrono::milliseconds(100));
  }
  if (rclcpp::ok()) {
    try {
      node->publish_shutdown_brake();
      RCLCPP_INFO(
        node->get_logger(), "shutdown: brake + hand brake command sent");
    } catch (const std::exception& exc) {
      std::fprintf(
        stderr, "[carla_control_adapter] shutdown brake failed: %s\n",
        exc.what());
    }
  }
  exec.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
