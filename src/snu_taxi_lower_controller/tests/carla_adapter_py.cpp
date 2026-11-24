// Test-only Python binding of the C++ adapter core (module
// carla_control_adapter), AdapterCore (the node's state machine) included for
// the node-level regressions. Built with BUILD_TESTING, never installed.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <string>
#include <vector>

#include "snu_taxi_lower_controller/carla_adapter.hpp"

namespace py = pybind11;
using namespace snu_taxi_lower_controller;

namespace {

  const char* level_name(LogLevel level) {
    switch (level) {
    case LogLevel::INFO:
      return "info";
    case LogLevel::WARN:
      return "warn";
    case LogLevel::ERROR:
      return "error";
    }
    return "?";
  }

  using BoolField = bool AdapterParams::*;
  using NumField = double AdapterParams::*;

}  // namespace

PYBIND11_MODULE(carla_control_adapter, m) {
  m.attr("STEER_MAX_EPS") = STEER_MAX_EPS;
  m.def("wheel_angle_limit", &wheel_angle_limit);
  m.def("normalized_steer", &normalized_steer);

  py::class_<CarlaControl>(m, "CarlaControl")
    .def_readonly("steer", &CarlaControl::steer)
    .def_readonly("rear_steer", &CarlaControl::rear_steer)
    .def_readonly("throttle", &CarlaControl::throttle)
    .def_readonly("brake", &CarlaControl::brake)
    .def_readonly("hand_brake", &CarlaControl::hand_brake);

  m.def(
    "actuator_to_carla", &actuator_to_carla, py::arg("delta_f"),
    py::arg("delta_r"), py::arg("throttle"), py::arg("brake"),
    py::arg("hand_brake"), py::arg("delta_f_max"), py::arg("delta_r_max"));
  m.def("brake_hold", &brake_hold);
  m.def("clock_seconds", &clock_seconds);
  m.def("wheel_ground_speed", &wheel_ground_speed);
  m.def("body_speed", &body_speed);
  m.def("stamp_seconds", &stamp_seconds);

  py::enum_<WatchdogState>(m, "WatchdogState")
    .value("FRESH", WatchdogState::FRESH)
    .value("STALE", WatchdogState::STALE)
    .value("NO_COMMAND", WatchdogState::NO_COMMAND)
    .value("CLOCK_JUMP", WatchdogState::CLOCK_JUMP);
  py::class_<CommandWatchdog> wd(m, "CommandWatchdog");
  wd.def(py::init<double>())
    .def("on_command", &CommandWatchdog::on_command)
    .def("age", &CommandWatchdog::age)
    .def("check", &CommandWatchdog::check)
    .def_readonly("timeout_s", &CommandWatchdog::timeout_s)
    .def_readonly("last_rx_s", &CommandWatchdog::last_rx_s);
  wd.attr("FRESH") = WatchdogState::FRESH;
  wd.attr("STALE") = WatchdogState::STALE;
  wd.attr("NO_COMMAND") = WatchdogState::NO_COMMAND;
  wd.attr("CLOCK_JUMP") = WatchdogState::CLOCK_JUMP;

  py::enum_<SafetyReason>(m, "SafetyReason")
    .value("OVERSPEED", SafetyReason::OVERSPEED)
    .value("MISMATCH", SafetyReason::MISMATCH)
    .value("EST_STALE", SafetyReason::EST_STALE);
  py::enum_<SafetyEvent>(m, "SafetyEvent")
    .value("TRIGGER", SafetyEvent::TRIGGER)
    .value("RELEASE", SafetyEvent::RELEASE);
  py::class_<SpeedSafety> ss(m, "SpeedSafety");
  ss.def(
      py::init<
        double, double, double, double, double, double, double, double, bool>(),
      py::arg("v_max"), py::arg("overspeed_margin") = 0.5,
      py::arg("overspeed_hold_s") = 0.3, py::arg("mismatch_mps") = 1.0,
      py::arg("mismatch_hold_s") = 1.0, py::arg("est_timeout_s") = 1.0,
      py::arg("stale_min_speed") = 0.3, py::arg("clear_s") = 2.0,
      py::arg("fault_latch") = true)
    .def("reset", &SpeedSafety::reset)
    .def("on_est", &SpeedSafety::on_est)
    .def("est_age", &SpeedSafety::est_age)
    .def("est_fresh", &SpeedSafety::est_fresh)
    .def("condition_age", &SpeedSafety::condition_age)
    .def("update", &SpeedSafety::update)
    .def_readonly("v_max", &SpeedSafety::v_max)
    .def_readonly("overspeed_limit", &SpeedSafety::overspeed_limit)
    .def_readonly("overspeed_hold_s", &SpeedSafety::overspeed_hold_s)
    .def_readonly("mismatch_mps", &SpeedSafety::mismatch_mps)
    .def_readonly("mismatch_hold_s", &SpeedSafety::mismatch_hold_s)
    .def_readonly("est_timeout_s", &SpeedSafety::est_timeout_s)
    .def_readonly("stale_min_speed", &SpeedSafety::stale_min_speed)
    .def_readonly("clear_s", &SpeedSafety::clear_s)
    .def_readonly("fault_latch", &SpeedSafety::fault_latch)
    .def_readonly("episodes", &SpeedSafety::episodes)
    .def_readonly("active", &SpeedSafety::active)
    .def_readonly("reason", &SpeedSafety::reason)
    .def_readonly("active_since_s", &SpeedSafety::active_since_s)
    .def_readonly("v_wheel", &SpeedSafety::v_wheel)
    .def_readonly("v_est", &SpeedSafety::v_est)
    .def_readonly("est_t", &SpeedSafety::est_t);
  ss.attr("OVERSPEED") = SafetyReason::OVERSPEED;
  ss.attr("MISMATCH") = SafetyReason::MISMATCH;
  ss.attr("EST_STALE") = SafetyReason::EST_STALE;
  ss.attr("TRIGGER") = SafetyEvent::TRIGGER;
  ss.attr("RELEASE") = SafetyEvent::RELEASE;

  // AdapterParams(**ros_parameters)
  py::class_<AdapterParams>(m, "AdapterParams")
    .def(py::init([](const py::kwargs& kwargs) {
      static const std::pair<const char*, NumField> nums[] = {
        {"delta_f_max_deg", &AdapterParams::delta_f_max_deg},
        {"delta_r_max_deg", &AdapterParams::delta_r_max_deg},
        {"watchdog_timeout_s", &AdapterParams::watchdog_timeout_s},
        {"watchdog_rate_hz", &AdapterParams::watchdog_rate_hz},
        {"summary_period_s", &AdapterParams::summary_period_s},
        {"v_max", &AdapterParams::v_max},
        {"overspeed_margin_mps", &AdapterParams::overspeed_margin_mps},
        {"overspeed_hold_s", &AdapterParams::overspeed_hold_s},
        {"speed_mismatch_mps", &AdapterParams::speed_mismatch_mps},
        {"mismatch_hold_s", &AdapterParams::mismatch_hold_s},
        {"est_timeout_s", &AdapterParams::est_timeout_s},
        {"est_stale_min_speed_mps", &AdapterParams::est_stale_min_speed_mps},
        {"safety_clear_s", &AdapterParams::safety_clear_s}};
      static const std::pair<const char*, BoolField> flags[] = {
        {"speed_safety_enable", &AdapterParams::speed_safety_enable},
        {"localization_fault_latch", &AdapterParams::localization_fault_latch}};
      AdapterParams p;
      for (const auto& item : kwargs) {
        const auto key = item.first.cast<std::string>();
        bool found = false;
        for (const auto& [name, field] : nums) {
          if (key == name) {
            p.*field = item.second.cast<double>();
            found = true;
          }
        }
        for (const auto& [name, field] : flags) {
          if (key == name) {
            p.*field = item.second.cast<bool>();
            found = true;
          }
        }
        if (!found) {
          throw py::type_error(
            "AdapterParams: unexpected keyword argument '" + key + "'");
        }
      }
      return p;
    }));

  py::class_<AdapterCore>(m, "AdapterCore")
    .def(
      py::init<const AdapterParams&, bool>(), py::arg("params"),
      py::arg("use_sim_time"))
    .def("on_actuator", &AdapterCore::on_actuator)
    .def("on_timer", &AdapterCore::on_timer)
    .def(
      "on_preclock_timer",
      [](AdapterCore& core, std::optional<double> now_s) {
        const auto r = core.on_preclock_timer(now_s);
        return py::make_tuple(
          r.cancel, r.control ? py::cast(*r.control) : py::none());
      })
    .def("on_wheel_odometry", &AdapterCore::on_wheel_odometry)
    .def("on_est_odometry", &AdapterCore::on_est_odometry)
    .def("shutdown_brake", &AdapterCore::shutdown_brake)
    .def(
      "take_logs",
      [](AdapterCore& core) {
        py::list out;
        for (const auto& rec : core.take_logs()) {
          out.append(py::make_tuple(level_name(rec.level), rec.text));
        }
        return out;
      })
    .def("describe", &AdapterCore::describe)
    .def_property_readonly("delta_f_max", &AdapterCore::delta_f_max)
    .def_property_readonly("delta_r_max", &AdapterCore::delta_r_max)
    .def_property_readonly(
      "mode",
      [](const AdapterCore& core) {
        return std::string(to_string(core.mode()));
      })
    .def_property_readonly(
      "safety", &AdapterCore::safety,
      py::return_value_policy::reference_internal);
}
