// Test-only Python binding of the C++ mapping (module lower_mapping) for
// tests/test_lower_mapping.py. Built with BUILD_TESTING, never installed.
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <string>
#include <utility>
#include <vector>

#include "snu_taxi_lower_controller/lower_mapping.hpp"

namespace py = pybind11;
using namespace snu_taxi_lower_controller;

namespace {

  // bool / non-number values -> ValueError
  double number(const std::string& what, py::handle value) {
    if (
      py::isinstance<py::bool_>(value) ||
      !(py::isinstance<py::int_>(value) || py::isinstance<py::float_>(value))) {
      throw py::value_error(
        what + " must be a number (got " + py::repr(value).cast<std::string>() +
        ")");
    }
    return value.cast<double>();
  }

  using ParamField = std::pair<const char*, double PedalMapParams::*>;
  const ParamField kParamFields[] = {
    {"a_max", &PedalMapParams::a_max},
    {"control_accel_deadband", &PedalMapParams::control_accel_deadband},
    {"control_throttle_max", &PedalMapParams::control_throttle_max},
    {"control_brake_max", &PedalMapParams::control_brake_max},
    {"control_brake_deadband", &PedalMapParams::control_brake_deadband},
    {"control_stop_hold_brake", &PedalMapParams::control_stop_hold_brake}};

  using VecField = std::pair<const char*, std::vector<double> PedalMapParams::*>;
  const VecField kVecFields[] = {
    {"pedal_map_speeds", &PedalMapParams::pedal_map_speeds},
    {"pedal_map_throttle", &PedalMapParams::pedal_map_throttle},
    {"pedal_map_throttle_accel", &PedalMapParams::pedal_map_throttle_accel},
    {"pedal_map_brake", &PedalMapParams::pedal_map_brake},
    {"pedal_map_brake_accel", &PedalMapParams::pedal_map_brake_accel}};

  PedalMapParams params_from_kwargs(const py::kwargs& kwargs) {
    PedalMapParams p;
    for (const auto& item : kwargs) {
      const auto key = item.first.cast<std::string>();
      bool found = false;
      for (const auto& [name, member] : kParamFields) {
        if (key == name) {
          p.*member = number(key, item.second);
          found = true;
        }
      }
      for (const auto& [name, member] : kVecFields) {
        if (key == name) {
          p.*member = item.second.cast<std::vector<double>>();
          found = true;
        }
      }
      if (!found) {
        throw py::type_error(
          "PedalMapParams: unexpected keyword argument '" + key + "'");
      }
    }
    return p;
  }

}  // namespace

PYBIND11_MODULE(lower_mapping, m) {
  m.def("f32", &f32);
  m.def("clampf", &clampf);
  m.def("speed_from_twist", &speed_from_twist);
  m.attr("STOP_HOLD_TARGET_MAX") = STOP_HOLD_TARGET_MAX;
  m.attr("STOP_HOLD_SPEED_MAX") = STOP_HOLD_SPEED_MAX;

  py::class_<PedalMapParams> params(m, "PedalMapParams");
  params.def(py::init(&params_from_kwargs));
  for (const auto& [name, member] : kParamFields) {
    params.def_readonly(name, member);
  }
  for (const auto& [name, member] : kVecFields) {
    params.def_readonly(name, member);
  }
  params.def("__eq__", [](const PedalMapParams& a, const PedalMapParams& b) {
    for (const auto& field : kParamFields) {
      if (!(a.*field.second == b.*field.second)) {
        return false;
      }
    }
    for (const auto& field : kVecFields) {
      if (!(a.*field.second == b.*field.second)) {
        return false;
      }
    }
    return true;
  });
  params.def("__repr__", [](const PedalMapParams& p) {
    std::string out = "PedalMapParams(";
    for (const auto& [name, member] : kParamFields) {
      out += std::string(name) + "=" +
        py::repr(py::float_(p.*member)).cast<std::string>() + ", ";
    }
    return out.substr(0, out.size() - 2) + ")";
  });

  m.def("sanitize_params", &sanitize_params);
  m.def(
    "accel_to_pedals", &accel_to_pedals, py::arg("accel"), py::arg("params"),
    py::arg("current_speed"), py::arg("v_target") = py::none());

  py::class_<ActuatorSetpoint>(m, "ActuatorSetpoint")
    .def_readonly("delta_f", &ActuatorSetpoint::delta_f)
    .def_readonly("delta_r", &ActuatorSetpoint::delta_r)
    .def_readonly("throttle", &ActuatorSetpoint::throttle)
    .def_readonly("brake", &ActuatorSetpoint::brake)
    .def_readonly("hand_brake", &ActuatorSetpoint::hand_brake);
  m.def(
    "map_command", &map_command, py::arg("delta_f"), py::arg("delta_r"),
    py::arg("accel"), py::arg("stop_request"), py::arg("hand_brake"),
    py::arg("current_speed"), py::arg("params"),
    py::arg("v_target") = py::none());
}
