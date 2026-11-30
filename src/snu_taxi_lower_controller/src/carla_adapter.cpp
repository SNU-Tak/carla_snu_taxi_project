#include "snu_taxi_lower_controller/carla_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <stdexcept>

#include "snu_taxi_lower_controller/lower_mapping.hpp"

namespace snu_taxi_lower_controller {

  namespace {

    constexpr float PI_F = static_cast<float>(M_PI);  // M_PIf32
    constexpr double RAD_TO_DEG = 180.0 / M_PI;

    std::string fmt(const char* format, ...) {
      char buf[1024];
      va_list args;
      va_start(args, format);
      std::vsnprintf(buf, sizeof(buf), format, args);
      va_end(args);
      return buf;
    }

    // max(lo, min(hi, v)) on doubles
    double clampd(double value, double lower, double upper) {
      return std::max(lower, std::min(upper, value));
    }

    float checked_delta_f_max(double deg) {
      const float value = wheel_angle_limit(deg);
      if (!(value > STEER_MAX_EPS && std::isfinite(value))) {
        throw std::invalid_argument(
          fmt("delta_f_max_deg must be > 0 (got %g)", deg));
      }
      return value;
    }

    // <= 0: rear steering off (rear_steer always 0)
    float checked_delta_r_max(double deg) {
      const float value = wheel_angle_limit(deg);
      if (!std::isfinite(value)) {
        throw std::invalid_argument(
          fmt("delta_r_max_deg out of range (got %g)", deg));
      }
      return value;
    }

    double checked_timeout(const AdapterParams& p) {
      if (!(p.watchdog_rate_hz > 0.0)) {
        throw std::invalid_argument(
          fmt("watchdog_rate_hz must be > 0 (got %g)", p.watchdog_rate_hz));
      }
      return p.watchdog_timeout_s;  // CommandWatchdog checks it
    }

  }  // namespace

  // ── pure mapping ──────────────────────────────────────────────────────────

  float wheel_angle_limit(double deg) {
    return std::max(0.0f, f32(deg) * PI_F / 180.0f);
  }

  float normalized_steer(double delta, float delta_max) {
    if (!(delta_max > STEER_MAX_EPS)) {
      return 0.0f;
    }
    return clampf(-f32(delta) / delta_max, -1.0f, 1.0f);
  }

  std::optional<CarlaControl> actuator_to_carla(
    double delta_f, double delta_r, double throttle, double brake,
    bool hand_brake, float delta_f_max, float delta_r_max) {
    if (!(std::isfinite(delta_f) && std::isfinite(delta_r) &&
          std::isfinite(throttle) && std::isfinite(brake))) {
      return std::nullopt;
    }
    return CarlaControl {
      normalized_steer(delta_f, delta_f_max),
      normalized_steer(delta_r, delta_r_max), clampd(throttle, 0.0, 1.0),
      clampd(brake, 0.0, 1.0), hand_brake};
  }

  CarlaControl brake_hold(
    const std::optional<CarlaControl>& last, bool hand_brake) {
    return CarlaControl {
      last ? last->steer : 0.0, last ? last->rear_steer : 0.0, 0.0, 1.0,
      hand_brake};
  }

  std::optional<double> clock_seconds(int64_t nanoseconds) {
    if (nanoseconds <= 0) {
      return std::nullopt;
    }
    return static_cast<double>(nanoseconds) * 1.0e-9;
  }

  // ── watchdog ──────────────────────────────────────────────────────────────

  const char* to_string(WatchdogState state) {
    switch (state) {
    case WatchdogState::FRESH:
      return "fresh";
    case WatchdogState::STALE:
      return "stale";
    case WatchdogState::NO_COMMAND:
      return "no_command";
    case WatchdogState::CLOCK_JUMP:
      return "clock_jump";
    }
    return "?";
  }

  CommandWatchdog::CommandWatchdog(double timeout): timeout_s(timeout) {
    if (!(std::isfinite(timeout) && timeout > 0.0)) {
      throw std::invalid_argument(
        fmt("watchdog timeout must be > 0 (got %g)", timeout));
    }
  }

  void CommandWatchdog::on_command(std::optional<double> now_s) {
    last_rx_s = now_s;
    arm_on_check_ = !now_s.has_value();
  }

  std::optional<double> CommandWatchdog::age(double now_s) const {
    if (!last_rx_s) {
      return std::nullopt;
    }
    return now_s - *last_rx_s;
  }

  WatchdogState CommandWatchdog::check(double now_s) {
    if (arm_on_check_) {
      arm_on_check_ = false;
      last_rx_s = now_s;
      return WatchdogState::FRESH;
    }
    if (!last_rx_s) {
      return WatchdogState::NO_COMMAND;
    }
    const double a = now_s - *last_rx_s;
    if (a < -TIME_EPS_S) {
      last_rx_s.reset();
      return WatchdogState::CLOCK_JUMP;
    }
    return a > timeout_s + TIME_EPS_S ? WatchdogState::STALE
                                      : WatchdogState::FRESH;
  }

  // ── speed safety ──────────────────────────────────────────────────────────

  std::optional<double> wheel_ground_speed(
    const std::vector<double>& wheel_omega,
    const std::vector<double>& wheel_radius) {
    const size_t n = std::min(wheel_omega.size(), wheel_radius.size());
    if (n == 0) {
      return std::nullopt;
    }
    double total = 0.0;
    for (size_t i = 0; i < n; ++i) {
      const double omega = wheel_omega[i];
      const double radius = wheel_radius[i];
      if (!(std::isfinite(omega) && std::isfinite(radius) && radius > 0.0)) {
        return std::nullopt;
      }
      total += std::fabs(omega) * radius;
    }
    return total / static_cast<double>(n);
  }

  std::optional<double> body_speed(double vx, double vy) {
    if (!(std::isfinite(vx) && std::isfinite(vy))) {
      return std::nullopt;
    }
    return std::hypot(vx, vy);
  }

  std::optional<double> stamp_seconds(int64_t sec, uint32_t nanosec) {
    const double value =
      static_cast<double>(sec) + static_cast<double>(nanosec) * 1.0e-9;
    if (!(value > 0.0)) {
      return std::nullopt;
    }
    return value;
  }

  const char* to_string(SafetyReason reason) {
    switch (reason) {
    case SafetyReason::OVERSPEED:
      return "overspeed";
    case SafetyReason::MISMATCH:
      return "est_mismatch";
    case SafetyReason::EST_STALE:
      return "est_stale";
    }
    return "?";
  }

  const char* to_string(SafetyEvent event) {
    return event == SafetyEvent::TRIGGER ? "trigger" : "release";
  }

  SpeedSafety::SpeedSafety(
    double v_max_, double margin, double overspeed_hold, double mismatch,
    double mismatch_hold, double est_timeout, double stale_min, double clear,
    bool fault_latch_)
      : v_max(v_max_),
        overspeed_limit(v_max_ + margin),
        overspeed_hold_s(overspeed_hold),
        mismatch_mps(mismatch),
        mismatch_hold_s(mismatch_hold),
        est_timeout_s(est_timeout),
        stale_min_speed(stale_min),
        clear_s(clear),
        fault_latch(fault_latch_) {
    const std::pair<const char*, double> values[] = {
      {"v_max", v_max_},
      {"overspeed_margin_mps", margin},
      {"overspeed_hold_s", overspeed_hold},
      {"speed_mismatch_mps", mismatch},
      {"mismatch_hold_s", mismatch_hold},
      {"est_timeout_s", est_timeout},
      {"est_stale_min_speed_mps", stale_min},
      {"safety_clear_s", clear}};
    for (const auto& [name, value] : values) {
      if (!(std::isfinite(value) && value >= 0.0)) {
        throw std::invalid_argument(
          fmt("%s must be finite and >= 0 (got %g)", name, value));
      }
    }
    const std::pair<const char*, double> positive[] = {
      {"v_max", v_max_},
      {"speed_mismatch_mps", mismatch},
      {"est_timeout_s", est_timeout}};
    for (const auto& [name, value] : positive) {
      if (!(value > 0.0)) {
        throw std::invalid_argument(
          fmt("%s must be > 0 (got %g)", name, value));
      }
    }
    reset();
  }

  void SpeedSafety::reset() {
    active = false;
    reason.reset();
    active_since_s.reset();
    v_wheel.reset();
    v_est.reset();
    est_t.reset();
    over_since_.reset();
    mismatch_since_.reset();
    clear_since_.reset();
    last_now_.reset();
    before_first_est_ = false;
  }

  bool SpeedSafety::on_est(
    std::optional<double> stamp_s, std::optional<double> rx_s, double v) {
    std::optional<double> sample_t = stamp_s;
    if (!sample_t || (rx_s && *sample_t > *rx_s + est_timeout_s)) {
      sample_t = rx_s;
    }
    if (!sample_t || !std::isfinite(v)) {
      return false;
    }
    est_t = *sample_t;
    v_est = v;
    return true;
  }

  std::optional<double> SpeedSafety::est_age(double now_s) const {
    if (!est_t) {
      return std::nullopt;
    }
    return now_s - *est_t;
  }

  bool SpeedSafety::est_fresh(double now_s) const {
    const auto a = est_age(now_s);
    return a && *a <= est_timeout_s + TIME_EPS_S;
  }

  double SpeedSafety::condition_age(double now_s) const {
    std::optional<double> since;
    if (reason == SafetyReason::OVERSPEED) {
      since = over_since_;
    } else if (reason == SafetyReason::MISMATCH) {
      since = mismatch_since_;
    }
    return since ? std::max(0.0, now_s - *since) : 0.0;
  }

  std::optional<SafetyEvent> SpeedSafety::update(double now_s, double v) {
    if (last_now_ && now_s < *last_now_ - TIME_EPS_S) {
      reset();  // sim time went back (CARLA restart): judgement and est sample
                // void
    }
    last_now_ = now_s;
    v_wheel = v;
    const bool fresh = est_fresh(now_s);
    const bool over = v > overspeed_limit;
    const bool mismatch = fresh && std::fabs(v - *v_est) > mismatch_mps;
    const bool stale = !fresh && v > stale_min_speed;
    if (over) {
      if (!over_since_) {
        over_since_ = now_s;
      }
    } else {
      over_since_.reset();
    }
    if (mismatch) {
      if (!mismatch_since_) {
        mismatch_since_ = now_s;
      }
    } else {
      mismatch_since_.reset();
    }

    if (!active) {
      std::optional<SafetyReason> r;
      if (over && now_s - *over_since_ > overspeed_hold_s + TIME_EPS_S) {
        r = SafetyReason::OVERSPEED;
      } else if (
        mismatch && now_s - *mismatch_since_ > mismatch_hold_s + TIME_EPS_S) {
        r = SafetyReason::MISMATCH;
      } else if (stale) {
        r = SafetyReason::EST_STALE;
      }
      if (!r) {
        return std::nullopt;
      }
      active = true;
      reason = r;
      active_since_s = now_s;
      clear_since_.reset();
      // stale before the first est sample: the car rolls (steep start) before
      // localization is up, not a localization fault -> hold it, but release
      // like an overspeed once est is fresh (2026-12-01: latched forever on the
      // -25 % starts, the stack never moved)
      before_first_est_ = (*r == SafetyReason::EST_STALE) && !est_t;
      ++episodes;
      return SafetyEvent::TRIGGER;
    }

    // localization faults stay latched until restart (fault_latch)
    if (
      fault_latch && !before_first_est_ &&
      (reason == SafetyReason::MISMATCH || reason == SafetyReason::EST_STALE)) {
      clear_since_.reset();
      return std::nullopt;
    }
    // latched: all three must stay false for clear_s in a row
    if (over || mismatch || stale) {
      clear_since_.reset();
      return std::nullopt;
    }
    if (!clear_since_) {
      clear_since_ = now_s;
    }
    if (now_s - *clear_since_ < clear_s - TIME_EPS_S) {
      return std::nullopt;
    }
    active = false;
    clear_since_.reset();
    return SafetyEvent::RELEASE;
  }

  // ── node state machine ───────────────────────────────────────────────────

  const char* to_string(AdapterCore::Mode mode) {
    switch (mode) {
    case AdapterCore::Mode::INITIAL:
      return "initial";
    case AdapterCore::Mode::PASS:
      return "pass";
    case AdapterCore::Mode::HOLD:
      return "hold";
    }
    return "?";
  }

  AdapterCore::AdapterCore(const AdapterParams& p, bool use_sim_time)
      : params_(p),
        delta_f_max_(checked_delta_f_max(p.delta_f_max_deg)),
        delta_r_max_(checked_delta_r_max(p.delta_r_max_deg)),
        watchdog_(checked_timeout(p)),
        safety_(
          p.v_max, p.overspeed_margin_mps, p.overspeed_hold_s,
          p.speed_mismatch_mps, p.mismatch_hold_s, p.est_timeout_s,
          p.est_stale_min_speed_mps, p.safety_clear_s,
          p.localization_fault_latch),
        clock_text_(use_sim_time ? "sim" : "wall") {
    params_.summary_period_s = std::max(0.0, p.summary_period_s);
  }

  std::string AdapterCore::describe(const std::string& est_topic) const {
    const std::string steer_text =
      fmt("steer = 1 at %g deg front", params_.delta_f_max_deg);
    const std::string rear_text = delta_r_max_ > STEER_MAX_EPS
      ? fmt("%g deg", delta_r_max_ * RAD_TO_DEG)
      : std::string("off (rear_steer = 0)");
    const SpeedSafety& s = safety_;
    const std::string safety_text = params_.speed_safety_enable
      ? fmt(
          "speed safety on (wheel speed vs %s): brake when the wheels exceed "
          "%g m/s "
          "(v_max %g + margin) for > %g s, differ from the est speed by > %g "
          "m/s for "
          "> %g s, or roll > %g m/s with no est for > %g s; release after %g s "
          "clear",
          est_topic.c_str(), s.overspeed_limit, s.v_max, s.overspeed_hold_s,
          s.mismatch_mps, s.mismatch_hold_s, s.stale_min_speed, s.est_timeout_s,
          s.clear_s)
      : std::string("speed safety OFF");
    return steer_text + ", rear " + rear_text +
      fmt("; watchdog %g s @ %g Hz (%s time); brake hold until the first "
          "actuator "
          "command; ",
          params_.watchdog_timeout_s, params_.watchdog_rate_hz,
          clock_text_.c_str()) +
      safety_text;
  }

  void AdapterCore::log(
    LogLevel level, std::string text, double throttle_s, std::string key) {
    logs_.push_back(
      LogRecord {level, std::move(text), throttle_s, std::move(key)});
  }

  std::vector<LogRecord> AdapterCore::take_logs() {
    std::vector<LogRecord> out;
    out.swap(logs_);
    return out;
  }

  CarlaControl AdapterCore::brake_hold_now() {
    // watchdog brake (steering / hand_brake of the last command); before the
    // first command (and after the clock went back) hand_brake for a sure stop
    ++n_hold_;
    return brake_hold(last_, last_ ? last_->hand_brake : true);
  }

  CarlaControl AdapterCore::shutdown_brake() const {
    return brake_hold(last_, true);
  }

  std::optional<CarlaControl> AdapterCore::on_actuator(
    double delta_f, double delta_r, double throttle, double brake,
    bool hand_brake, std::optional<double> now_s) {
    const auto ctrl = actuator_to_carla(
      delta_f, delta_r, throttle, brake, hand_brake, delta_f_max_, delta_r_max_);
    if (!ctrl) {
      ++n_dropped_;
      log(
        LogLevel::WARN,
        fmt(
          "dropped a non-finite actuator command (delta_f %g, delta_r %g, "
          "throttle %g, "
          "brake %g; %ld so far) — the watchdog brakes if this persists",
          delta_f, delta_r, throttle, brake, n_dropped_),
        2.0, "dropped");
      return std::nullopt;
    }
    // now_s nullopt: before the first /clock -> the watchdog arms on the
    // first valid tick
    if (mode_ == Mode::INITIAL) {
      log(
        LogLevel::INFO,
        std::string("first actuator command — passing through") +
          (now_s
             ? ""
             : " (no /clock yet: the watchdog arms on the first sim tick)"));
    } else if (mode_ == Mode::HOLD) {
      const double held_s = now_s ? std::max(0.0, *now_s - hold_since_s_) : 0.0;
      log(
        LogLevel::INFO,
        fmt("actuator commands resumed after a %.2f s brake hold", held_s));
    }
    mode_ = Mode::PASS;
    watchdog_.on_command(now_s);
    last_ = ctrl;
    ++n_cmd_;
    if (safety_.active) {
      // speed safety latched: steering / hand_brake as commanded,
      // throttle 0 / brake 1
      ++n_overridden_;
      return brake_hold(ctrl, ctrl->hand_brake);
    }
    return ctrl;
  }

  AdapterCore::PreclockResult AdapterCore::on_preclock_timer(
    std::optional<double> now_s) {
    if (now_s) {
      return {true, std::nullopt};  // clock started: the sim timer takes over
    }
    if (mode_ == Mode::INITIAL) {
      return {false, brake_hold_now()};
    }
    return {false, std::nullopt};
  }

  std::optional<CarlaControl> AdapterCore::on_timer(
    std::optional<double> now_s) {
    if (!now_s) {
      return std::nullopt;  // before the first /clock: on_preclock_timer's job
    }
    const double now = *now_s;
    const WatchdogState state = watchdog_.check(now);
    if (state == WatchdogState::CLOCK_JUMP) {
      log(
        LogLevel::WARN,
        clock_text_ +
          " time jumped back (CARLA restart?) — brake hold until the next "
          "actuator command" +
          (safety_.active ? "; speed safety hold cleared" : ""));
      mode_ = Mode::INITIAL;
      last_.reset();
      summary_last_s_.reset();
      safety_.reset();
    } else if (state == WatchdogState::STALE && mode_ == Mode::PASS) {
      log(
        LogLevel::WARN,
        fmt(
          "no actuator command for %.2f s (%s) — brake hold (throttle 0, brake "
          "1, steering "
          "kept) until commands resume",
          *watchdog_.age(now), clock_text_.c_str()));
      mode_ = Mode::HOLD;
      hold_since_s_ = now;
    }
    std::optional<CarlaControl> out;
    if (state != WatchdogState::FRESH) {
      out = brake_hold_now();
    }
    maybe_log_summary(now);
    return out;
  }

  std::optional<CarlaControl> AdapterCore::on_wheel_odometry(
    const std::vector<double>& wheel_omega,
    const std::vector<double>& wheel_radius, std::optional<double> now_s) {
    if (!params_.speed_safety_enable) {
      return std::nullopt;
    }
    return update_speed_safety(wheel_omega, wheel_radius, now_s);
  }

  void AdapterCore::on_est_odometry(
    double vx, double vy, int64_t stamp_sec, uint32_t stamp_nanosec,
    std::optional<double> now_s) {
    const auto v_est = body_speed(vx, vy);
    if (!v_est) {
      log(
        LogLevel::WARN,
        "est odometry with a non-finite twist ignored by the speed safety", 5.0,
        "est_twist");
      return;
    }
    safety_.on_est(stamp_seconds(stamp_sec, stamp_nanosec), now_s, *v_est);
  }

  // every sim tick: overspeed / est mismatch / est stale from the car's
  // own wheel speed
  std::optional<CarlaControl> AdapterCore::update_speed_safety(
    const std::vector<double>& wheel_omega,
    const std::vector<double>& wheel_radius, std::optional<double> now_s) {
    const auto v_wheel = wheel_ground_speed(wheel_omega, wheel_radius);
    if (!v_wheel) {
      ++n_wheel_speed_bad_;
      log(
        LogLevel::WARN,
        "wheel_odometry without usable wheel_omega / wheel_radius — the speed "
        "safety cannot "
        "check this tick",
        5.0, "wheel_speed");
      return std::nullopt;
    }
    if (!now_s) {
      return std::nullopt;  // before the first /clock: no decision without a time
    }
    const double now = *now_s;
    const bool was_active = safety_.active;
    const auto event = safety_.update(now, *v_wheel);
    if (!event && was_active && !safety_.active) {
      // update() reset on sim time going back (CARLA restart), before
      // the watchdog timer
      log(
        LogLevel::WARN,
        clock_text_ +
          " time jumped back (CARLA restart?) — speed safety hold cleared");
    }
    if (event == SafetyEvent::TRIGGER) {
      log(
        LogLevel::ERROR,
        "SPEED SAFETY: " + safety_reason_text(now) +
          fmt(
            " — overriding actuator commands with throttle 0, brake 1 "
            "(steering passed "
            "through) until the condition is clear for %g s. Localization lost "
            "(left the "
            "map coverage?) or a runaway controller: check the est pose.",
            safety_.clear_s));
      // override the last command already applied in CARLA (accelerating)
      // right away
      return brake_hold(last_, last_ ? last_->hand_brake : true);
    }
    if (event == SafetyEvent::RELEASE) {
      // trigger time (now when unknown or 0)
      const double since =
        safety_.active_since_s && *safety_.active_since_s != 0.0
        ? *safety_.active_since_s
        : now;
      log(
        LogLevel::WARN,
        fmt(
          "speed safety released after a %.1f s brake hold (clear for %g s: "
          "wheels %.2f "
          "m/s, %s) — actuator commands pass again",
          now - since, safety_.clear_s, *v_wheel, est_text(now).c_str()));
    }
    return std::nullopt;
  }

  std::string AdapterCore::est_text(double now_s) const {
    const auto age = safety_.est_age(now_s);
    if (!age) {
      return "no est odometry received";
    }
    return fmt("est %.2f m/s (%.2f s old)", *safety_.v_est, *age);
  }

  std::string AdapterCore::safety_reason_text(double now_s) const {
    const SpeedSafety& s = safety_;
    const double v = s.v_wheel.value_or(std::nan(""));
    if (s.reason == SafetyReason::OVERSPEED) {
      return fmt(
        "wheel speed %.2f m/s > %g m/s (v_max %g + margin) for %.2f s (%s)", v,
        s.overspeed_limit, s.v_max, s.condition_age(now_s),
        est_text(now_s).c_str());
    }
    if (s.reason == SafetyReason::MISMATCH) {
      return fmt(
        "wheel speed %.2f m/s vs %s: differ by > %g m/s for %.2f s", v,
        est_text(now_s).c_str(), s.mismatch_mps, s.condition_age(now_s));
    }
    return fmt(
      "wheels roll at %.2f m/s with no fresh est odometry (%s; timeout %g s)",
      v, est_text(now_s).c_str(), s.est_timeout_s);
  }

  void AdapterCore::maybe_log_summary(double now_s) {
    if (params_.summary_period_s <= 0.0) {
      return;
    }
    if (!summary_last_s_ || now_s < *summary_last_s_) {
      summary_last_s_ = now_s;
      return;
    }
    if (now_s - *summary_last_s_ < params_.summary_period_s) {
      return;
    }
    summary_last_s_ = now_s;
    const std::string last_text = !last_
      ? std::string("none")
      : fmt(
          "steer %+.3f rear %+.3f thr %.2f brk %.2f%s", last_->steer,
          last_->rear_steer, last_->throttle, last_->brake,
          last_->hand_brake ? " hb" : "");
    const SpeedSafety& s = safety_;
    std::string safety_text;
    if (!params_.speed_safety_enable) {
      safety_text = "off";
    } else {
      const std::string wheel_text = s.v_wheel
        ? fmt("wheels %.2f m/s", *s.v_wheel)
        : std::string("no wheel speed yet");
      safety_text = (s.active ? std::string("HOLD (") +
                         (s.reason ? to_string(*s.reason) : "None") + ")"
                              : std::string("ok")) +
        fmt(", episodes %d, overridden %ld, ", s.episodes, n_overridden_) +
        wheel_text + ", " + est_text(now_s) +
        (n_wheel_speed_bad_
           ? fmt(", unusable wheel speed %ld", n_wheel_speed_bad_)
           : std::string());
    }
    log(
      LogLevel::INFO,
      fmt(
        "summary: %s; commands %ld (dropped %ld), brake-hold ticks %ld; last "
        "command ",
        to_string(mode_), n_cmd_, n_dropped_, n_hold_) +
        last_text + "; speed safety " + safety_text);
  }

}  // namespace snu_taxi_lower_controller
