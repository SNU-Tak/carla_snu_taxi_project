#include "snu_taxi_lower_controller/lower_mapping.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>

namespace snu_taxi_lower_controller {

  namespace {

    std::string fmtg(double v) {
      char buf[64];
      std::snprintf(buf, sizeof(buf), "%g", v);
      return buf;
    }

    bool finite_speed(const std::optional<double>& v) {
      return v.has_value() && std::isfinite(*v);
    }

    std::vector<float> to_f32(const std::vector<double>& v) {
      std::vector<float> out(v.size());
      for (std::size_t i = 0; i < v.size(); ++i) {
        out[i] = static_cast<float>(v[i]);
      }
      return out;
    }

    // "" = a usable table, else what is wrong with it
    std::string pedal_map_error(const PedalMapParams& p) {
      const std::size_t nv = p.pedal_map_speeds.size();
      const std::size_t nt = p.pedal_map_throttle.size();
      const std::size_t nb = p.pedal_map_brake.size();
      if (nv < 1 || nt < 2 || nb < 1) {
        return "table missing or too small (needs >= 1 speed, >= 2 throttle "
               "and >= 1 brake values; the launch passes pedal_map_<name>.yaml)";
      }
      if (
        p.pedal_map_throttle_accel.size() != nv * nt ||
        p.pedal_map_brake_accel.size() != nv * nb) {
        return "acceleration tables must have speeds x pedal values";
      }
      if (p.pedal_map_throttle.front() != 0.0) {
        return "the first throttle value must be 0 (coast)";
      }
      for (const auto* v :
           {&p.pedal_map_speeds, &p.pedal_map_throttle, &p.pedal_map_brake,
            &p.pedal_map_throttle_accel, &p.pedal_map_brake_accel}) {
        for (double x : *v) {
          if (!std::isfinite(x)) {
            return "non-finite value";
          }
        }
      }
      for (std::size_t i = 1; i < nv; ++i) {
        if (!(p.pedal_map_speeds[i] > p.pedal_map_speeds[i - 1])) {
          return "speeds must increase";
        }
      }
      for (std::size_t i = 1; i < nt; ++i) {
        if (!(p.pedal_map_throttle[i] > p.pedal_map_throttle[i - 1])) {
          return "throttle values must increase";
        }
      }
      for (std::size_t i = 0; i < nb; ++i) {
        if (!(p.pedal_map_brake[i] > (i ? p.pedal_map_brake[i - 1] : 0.0))) {
          return "brake values must be > 0 and increase";
        }
      }
      return "";
    }

    // pedal map lookup: table row at v, curve inversion, pedals from the map
    std::vector<float> table_row(
      const std::vector<float>& speeds, const std::vector<float>& table,
      std::size_t ncol, float v) {
      const std::size_t nv = speeds.size();
      std::size_t i0 = 0;
      std::size_t i1 = 0;
      float w = 0.0f;
      if (v >= speeds.back()) {
        i0 = i1 = nv - 1;
      } else if (v > speeds.front()) {
        while (i1 < nv && speeds[i1] < v) {
          ++i1;
        }
        i0 = i1 - 1;
        w = (v - speeds[i0]) / std::max(1.0e-6f, speeds[i1] - speeds[i0]);
      }
      std::vector<float> row(ncol);
      for (std::size_t c = 0; c < ncol; ++c) {
        row[c] = (1.0f - w) * table[i0 * ncol + c] + w * table[i1 * ncol + c];
      }
      return row;
    }

    float invert_curve(
      const std::vector<float>& xs, const std::vector<float>& ys, float y,
      float sign) {
      const std::size_t n = std::min(xs.size(), ys.size());
      if (n == 0) {
        return 0.0f;
      }
      if (n == 1 || sign * (y - ys[0]) <= 0.0f) {
        return xs[0];
      }
      std::size_t i = 1;
      while (i < n - 1 && sign * (y - ys[i]) > 0.0f) {
        ++i;
      }
      const float dy = ys[i] - ys[i - 1];
      const float t = (std::fabs(dy) > 1.0e-6f) ? (y - ys[i - 1]) / dy : 1.0f;
      return xs[i - 1] + t * (xs[i] - xs[i - 1]);
    }

    void pedals_from_map(
      const PedalMapParams& p, float a, float v, float* throttle,
      float* brake) {
      *throttle = 0.0f;
      *brake = 0.0f;
      const std::vector<float> speeds = to_f32(p.pedal_map_speeds);
      const std::vector<float> thr_grid = to_f32(p.pedal_map_throttle);
      const std::vector<float> brk_grid = to_f32(p.pedal_map_brake);
      const std::size_t nt = thr_grid.size();
      const std::size_t nb = brk_grid.size();
      std::vector<float> thr = table_row(
        speeds, to_f32(p.pedal_map_throttle_accel), nt, std::max(0.0f, v));
      for (std::size_t i = 1; i < nt; ++i) {
        thr[i] = std::max(thr[i], thr[i - 1] + 1.0e-4f);  // monotonic guard
      }
      const float a0 = thr[0];
      const float accel_band = f32(p.control_accel_deadband);
      const float brake_band =
        std::max(accel_band, f32(p.control_brake_deadband));
      if (a > a0 + accel_band) {
        *throttle = clampf(
          invert_curve(thr_grid, thr, a, 1.0f), 0.0f,
          f32(p.control_throttle_max));
      } else if (a < a0 - brake_band) {
        const std::vector<float> brk = table_row(
          speeds, to_f32(p.pedal_map_brake_accel), nb, std::max(0.0f, v));
        std::vector<float> bx(nb + 1, 0.0f);
        std::vector<float> by(nb + 1, a0);
        for (std::size_t i = 0; i < nb; ++i) {
          bx[i + 1] = brk_grid[i];
          by[i + 1] = std::min(brk[i], by[i] - 1.0e-4f);
        }
        *brake = clampf(
          invert_curve(bx, by, a, -1.0f), 0.0f, f32(p.control_brake_max));
      }
    }

  }  // namespace

  float f32(double value) {
    // round to nearest even: from the midpoint FLT_MAX + ulp / 2 =
    // 2^128 - 2^103
    // on, the result is inf (the plain cast is undefined there)
    if (std::fabs(value) >= 0x1.ffffffp+127) {
      return std::copysign(std::numeric_limits<float>::infinity(), value);
    }
    return static_cast<float>(value);
  }

  float clampf(float value, float lower, float upper) {
    return std::max(lower, std::min(upper, value));
  }

  float speed_from_twist(double vx, double vy) {
    const float x = f32(vx);
    const float y = f32(vy);
    return std::sqrt(x * x + y * y);
  }

  PedalMapParams sanitize_params(const PedalMapParams& p) {
    const std::pair<const char*, double> fields[] = {
      {"a_max", p.a_max},
      {"control_accel_deadband", p.control_accel_deadband},
      {"control_throttle_max", p.control_throttle_max},
      {"control_brake_max", p.control_brake_max},
      {"control_brake_deadband", p.control_brake_deadband},
      {"control_stop_hold_brake", p.control_stop_hold_brake}};
    for (const auto& [name, value] : fields) {
      if (!std::isfinite(f32(value))) {
        throw std::invalid_argument(
          std::string(name) + " must be a finite float32 value (got " +
          fmtg(value) + ")");
      }
    }
    if (!(f32(p.a_max) > 0.0f)) {
      throw std::invalid_argument(
        "a_max must be > 0 (got " + fmtg(p.a_max) + ")");
    }
    PedalMapParams out;
    out.a_max = f32(p.a_max);
    out.control_accel_deadband = std::max(0.0f, f32(p.control_accel_deadband));
    out.control_throttle_max = clampf(f32(p.control_throttle_max), 0.0f, 1.0f);
    out.control_brake_max = clampf(f32(p.control_brake_max), 0.0f, 1.0f);
    out.control_brake_deadband = std::max(0.0f, f32(p.control_brake_deadband));
    out.control_stop_hold_brake =
      clampf(f32(p.control_stop_hold_brake), 0.0f, 1.0f);
    // measured pedal map: float32 values, checked
    const auto round32 = [](const std::vector<double>& v) {
      std::vector<double> o(v.size());
      for (std::size_t i = 0; i < v.size(); ++i) {
        o[i] = static_cast<double>(f32(v[i]));
      }
      return o;
    };
    out.pedal_map_speeds = round32(p.pedal_map_speeds);
    out.pedal_map_throttle = round32(p.pedal_map_throttle);
    out.pedal_map_throttle_accel = round32(p.pedal_map_throttle_accel);
    out.pedal_map_brake = round32(p.pedal_map_brake);
    out.pedal_map_brake_accel = round32(p.pedal_map_brake_accel);
    const std::string error = pedal_map_error(out);
    if (!error.empty()) {
      throw std::invalid_argument("control_pedal_map_*: " + error);
    }
    return out;
  }

  std::pair<float, float> accel_to_pedals(
    double accel, const PedalMapParams& p, std::optional<double> current_speed,
    std::optional<double> v_target) {
    const float a_max = f32(p.a_max);
    const float a = clampf(f32(accel), -a_max, a_max);
    const float hold_brake = f32(p.control_stop_hold_brake);
    const bool speed_known = finite_speed(current_speed);
    float throttle = 0.0f;
    float brake = 0.0f;
    if (speed_known) {
      pedals_from_map(p, a, f32(*current_speed), &throttle, &brake);
    } else {
      // no odometry yet: hold the car instead of driving on a guess
      brake = hold_brake > 0.0f ? hold_brake : f32(p.control_brake_max);
    }
    if (
      hold_brake > 0.0f && v_target.has_value() && std::isfinite(*v_target) &&
      f32(*v_target) < STOP_HOLD_TARGET_MAX) {
      if (!speed_known || f32(*current_speed) < STOP_HOLD_SPEED_MAX) {
        throttle = 0.0f;
        brake = std::max(brake, hold_brake);
      }
    }
    return {throttle, brake};
  }

  std::optional<ActuatorSetpoint> map_command(
    double delta_f, double delta_r, double accel, bool stop_request,
    bool hand_brake, std::optional<double> current_speed,
    const PedalMapParams& params, std::optional<double> v_target) {
    if (stop_request) {
      // stop command: throttle 0, brake 1
      return ActuatorSetpoint {
        std::isfinite(delta_f) ? delta_f : 0.0,
        std::isfinite(delta_r) ? delta_r : 0.0, 0.0, 1.0, hand_brake};
    }
    if (!(std::isfinite(delta_f) && std::isfinite(delta_r) &&
          std::isfinite(accel))) {
      return std::nullopt;
    }
    const auto [throttle, brake] =
      accel_to_pedals(accel, params, current_speed, v_target);
    // drive command: hand_brake = false
    return ActuatorSetpoint {delta_f, delta_r, throttle, brake, false};
  }

}  // namespace snu_taxi_lower_controller
