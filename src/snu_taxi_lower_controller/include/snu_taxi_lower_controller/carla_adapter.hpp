// CARLA control adapter core (no ROS): the mapping and the state machine of
// the carla_control_adapter node. The node only moves messages and timers;
// all decisions are here (offline-testable).
//
//   /control/<ego>/actuator (ActuatorCommand)
//       -> /carla/<ego>/vehicle_control_cmd (CarlaEgoVehicleControl)
//   /carla/<ego>/wheel_odometry (CarlaWheelOdometry) -> wheel speed for the
//       speed safety
//
// Command mapping (float32, as CARLA takes it):
//   delta_f, delta_r = front / rear wheel angles [rad, left +]
//   steer      = clamp(-delta_f / delta_f_max, -1, 1)
//   rear_steer = clamp(-delta_r / delta_r_max, -1, 1)
//                (delta_r_max <= 0: 0, rear steering off)
//   delta_max  = (float)deg * M_PIf32 / 180.0f
//   (wheel angle left +, CARLA steer right +). CARLA rate-limits and
//   speed-scales the front steering on the server; the rear applies at once.
//   throttle, brake = clamp(., 0, 1); hand_brake as is; gear 1,
//   manual_gear_shift / reverse false; header.stamp copied. A command with a
//   non-finite value is dropped (the watchdog brakes if that persists).
//
// Watchdog (CARLA keeps the last command forever):
//   watchdog_timeout_s (sim) after the last ActuatorCommand, a brake hold
//   (throttle 0, brake 1, steering / hand_brake of the last command) at
//   watchdog_rate_hz (sim timer); straight back to pass-through on the next
//   command. Same hold before the first command (steering 0, hand_brake
//   true). Sim time going back (CARLA restart): back to the
//   before-first-command state. On SIGINT / SIGTERM one more brake +
//   hand_brake command (best effort). Note: the sim gap between commands must
//   stay below the timeout (actuation publishes every tick).
//   Before the first /clock (use_sim_time: now() == 0, the sim timer does not
//   run): a steady (wall) timer at the same rate sends the before-first-command
//   hold. Commands in that window pass through without a receive time; the
//   watchdog arms at the first valid sim tick (a 0 receive time would make the
//   first tick's age the whole sim time: a false STALE brake right after a
//   command had passed).
//
// Speed safety (independent of command freshness: the 'fresh but wrong
// command' the watchdog cannot see):
//   An estimated localization once froze at speed 0 while still publishing
//   (fresh); the planner saw a car at rest and kept accelerating (throttle
//   0.75) -> fresh commands, silent watchdog, runaway to 8.25 m/s and a crash.
//   So the car's own wheel speed (independent of est) is checked on every sim
//   tick:
//     v_wheel = mean(|wheel_omega_i| * wheel_radius_i)
//               (/carla/<ego>/wheel_odometry)
//     v_est   = hypot(vx, vy)
//               (/localization/<ego>/odometry body twist, SensorDataQoS)
//   overspeed  v_wheel > v_max + overspeed_margin_mps for more than
//              overspeed_hold_s
//   mismatch   est fresh (stamp age <= est_timeout_s) and |v_wheel - v_est| >
//              speed_mismatch_mps for more than mismatch_hold_s
//   est stale  no est for more than est_timeout_s (never received included)
//              and v_wheel > est_stale_min_speed_mps (immediate: the timeout
//              is the hold)
//   Any of them latches: incoming commands become throttle 0, brake 1
//   (steering / hand_brake = the command's) + one brake right at the trigger
//   tick. ERROR log once per episode. Released after all three are clear for
//   safety_clear_s in a row (commands pass again). v_wheel is the wheel contact
//   speed, a bit above the centre speed in tight turns (counter phase,
//   wheelbase 2.5 m, R 4 m: ~+5 %).
//   Localization faults (mismatch, est stale) stay latched until restart with
//   localization_fault_latch (default): at rest a frozen est and a good one
//   look the same, and releasing after 2 s repeated 'stop -> launch -> trigger'
//   at ~1.5 m/s each time (reproduced in CARLA). Only overspeed auto-releases.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace snu_taxi_lower_controller {

  // normalise only if delta_max > 1e-6f, else 0
  inline constexpr float STEER_MAX_EPS = 1.0e-6f;

  // [deg] -> [rad] in float32:
  // max(0, (float)deg * M_PIf32 / 180.0f)
  float wheel_angle_limit(double deg);

  // wheel angle [rad, left +] -> CARLA steer / rear_steer [-1, 1, right +]:
  // delta_max > 1e-6f ? clampf(-delta / delta_max, -1, 1) : 0 (float32)
  float normalized_steer(double delta, float delta_max);

  // CarlaEgoVehicleControl content (no header / gear fields)
  struct CarlaControl {
    double steer;  // [-1, 1], right +
    double rear_steer;  // [-1, 1], right +
    double throttle;  // [0, 1]
    double brake;  // [0, 1]
    bool hand_brake;
  };

  // ActuatorCommand -> CarlaControl; nullopt (drop) on a non-finite value
  std::optional<CarlaControl> actuator_to_carla(
    double delta_f, double delta_r, double throttle, double brake,
    bool hand_brake, float delta_f_max, float delta_r_max);

  // watchdog / before-first-command / shutdown brake: throttle 0, brake 1,
  // steering of the last command (0 without one)
  CarlaControl brake_hold(
    const std::optional<CarlaControl>& last, bool hand_brake);

  // node clock now() [ns] -> [s]; <= 0 = clock not started (use_sim_time,
  // before the first /clock) -> nullopt
  std::optional<double> clock_seconds(int64_t nanoseconds);

  // Freshness of the last command (sim receive time); stale when age >
  // timeout. Float seconds with a 1 ns margin so float noise at sim tick
  // boundaries (0.05 s x 6 = 0.3 s) does not flip the branch. A command
  // received before the clock started has no receive time: on_command(nullopt)
  // marks it and the next check() (first valid tick) arms with its time.
  enum class WatchdogState { FRESH, STALE, NO_COMMAND, CLOCK_JUMP };
  const char* to_string(WatchdogState state);

  class CommandWatchdog {
  public:
    static constexpr double TIME_EPS_S = 1.0e-9;
    explicit CommandWatchdog(double timeout_s);
    void on_command(std::optional<double> now_s);
    std::optional<double> age(double now_s) const;
    WatchdogState check(double now_s);

    double timeout_s;
    std::optional<double> last_rx_s;

  private:
    bool arm_on_check_ = false;  // command without a time -> arm on check()
  };

  // wheel contact speed [m/s] = mean(|omega_i| * r_i): the car's own speed,
  // independent of est. The bridge's wheel_omega is the GT body motion
  // projected on each wheel (no slip, negative backwards): the centre speed
  // when driving straight, a bit more in turns. nullopt (no decision this
  // tick): no pair, or a non-finite value / radius <= 0. Uses the shorter
  // length.
  std::optional<double> wheel_ground_speed(
    const std::vector<double>& wheel_omega,
    const std::vector<double>& wheel_radius);

  // est odometry body twist -> hypot(vx, vy); nullopt if non-finite
  std::optional<double> body_speed(double vx, double vy);

  // header.stamp -> [s]; <= 0 (no stamp) -> nullopt
  std::optional<double> stamp_seconds(int64_t sec, uint32_t nanosec);

  // Vehicle-side speed safety (see the top of this file).
  //   on_est(stamp, receive time, v_est): sample time = stamp; the receive
  //     time when there is no stamp or the stamp is more than est_timeout_s
  //     ahead of it (a clock-skewed est must not look fresh forever).
  //   update(now, v_wheel): every sim tick -> TRIGGER / RELEASE / nullopt.
  //   Hold times count from the first tick a condition is true; release needs
  //   all three raw conditions false for clear_s in a row (restarts on any
  //   true tick). Time going back (CARLA restart) resets everything but the
  //   episode count. 1 ns margin like CommandWatchdog.
  enum class SafetyReason { OVERSPEED, MISMATCH, EST_STALE };
  enum class SafetyEvent { TRIGGER, RELEASE };
  const char* to_string(SafetyReason reason);
  const char* to_string(SafetyEvent event);

  class SpeedSafety {
  public:
    static constexpr double TIME_EPS_S = 1.0e-9;
    explicit SpeedSafety(
      double v_max, double overspeed_margin = 0.5,
      double overspeed_hold_s = 0.3, double mismatch_mps = 1.0,
      double mismatch_hold_s = 1.0, double est_timeout_s = 1.0,
      double stale_min_speed = 0.3, double clear_s = 2.0,
      bool fault_latch = true);

    void reset();  // initial state (latch off, est sample forgotten)
    // false when no sample time can be set (no stamp and no receive time)
    bool on_est(
      std::optional<double> stamp_s, std::optional<double> rx_s, double v_est);
    std::optional<double> est_age(double now_s) const;
    bool est_fresh(double now_s) const;
    // time since the trigger condition became true (log text at the
    // trigger tick)
    double condition_age(double now_s) const;
    std::optional<SafetyEvent> update(double now_s, double v_wheel);

    double v_max, overspeed_limit, overspeed_hold_s, mismatch_mps,
      mismatch_hold_s;
    double est_timeout_s, stale_min_speed, clear_s;
    bool fault_latch;
    int episodes = 0;

    bool active = false;
    std::optional<SafetyReason> reason;  // condition of this episode
    std::optional<double> active_since_s;
    std::optional<double> v_wheel;  // of the last update (logs)
    std::optional<double> v_est;
    std::optional<double> est_t;  // latest est sample time

  private:
    std::optional<double> over_since_, mismatch_since_, clear_since_, last_now_;
    bool before_first_est_ = false;  // EST_STALE fired before any est sample (not latched)
  };

  // carla_control_adapter ROS parameters (same names and defaults; the
  // vehicle defaults = the zoox values the launch passes)
  struct AdapterParams {
    double delta_f_max_deg = 30.0;  // launch: vehicle_delta_f_max_deg
    double delta_r_max_deg =
      30.0;  // launch: vehicle_delta_r_max_deg (0 = rear steering off)
    double watchdog_timeout_s = 0.3;  // [s, sim]
    double watchdog_rate_hz = 20.0;  // [Hz, sim]
    double summary_period_s = 10.0;  // [s, sim] status summary log (0 = off)
    bool speed_safety_enable = true;  // false: no est subscription either
    double v_max = 8.33;  // [m/s] launch: the chain v_max (vehicle_v_max)
    double overspeed_margin_mps = 0.5;
    double overspeed_hold_s = 0.3;
    double speed_mismatch_mps = 1.0;
    double mismatch_hold_s = 1.0;
    double est_timeout_s = 1.0;
    double est_stale_min_speed_mps = 0.3;
    double safety_clear_s = 2.0;
    bool localization_fault_latch = true;
  };

  enum class LogLevel { INFO, WARN, ERROR };
  struct LogRecord {
    LogLevel level;
    std::string text;
    double throttle_s;  // > 0: at most once per throttle_s per key
    std::string key;
  };

  // The node's state machine. Times are node clock seconds, nullopt = clock
  // not started (use_sim_time before the first /clock). Each handler returns
  // what to publish; logs queue up for take_logs().
  class AdapterCore {
  public:
    enum class Mode {
      INITIAL,
      PASS,
      HOLD
    };  // before first command | pass | watchdog hold

    // throws std::invalid_argument on invalid parameters
    AdapterCore(const AdapterParams& params, bool use_sim_time);

    // control to publish with the command's stamp; nullopt = dropped
    std::optional<CarlaControl> on_actuator(
      double delta_f, double delta_r, double throttle, double brake,
      bool hand_brake, std::optional<double> now_s);
    // sim timer tick: brake hold to publish (stamp = now)
    std::optional<CarlaControl> on_timer(std::optional<double> now_s);
    // steady timer before the first /clock: cancel = clock started
    // (stop the timer)
    struct PreclockResult {
      bool cancel;
      std::optional<CarlaControl> control;
    };
    PreclockResult on_preclock_timer(std::optional<double> now_s);
    // wheel odometry (speed safety tick): an immediate brake to publish
    // (stamp = now) when the speed safety triggers
    std::optional<CarlaControl> on_wheel_odometry(
      const std::vector<double>& wheel_omega,
      const std::vector<double>& wheel_radius, std::optional<double> now_s);
    void on_est_odometry(
      double vx, double vy, int64_t stamp_sec, uint32_t stamp_nanosec,
      std::optional<double> now_s);
    // shutdown: brake + hand_brake (CARLA keeps it)
    CarlaControl shutdown_brake() const;

    std::vector<LogRecord> take_logs();
    // 'ready' log text after the topics
    std::string describe(const std::string& est_topic) const;

    float delta_f_max() const {
      return delta_f_max_;
    }
    float delta_r_max() const {
      return delta_r_max_;
    }
    double rate_hz() const {
      return params_.watchdog_rate_hz;
    }
    bool safety_enabled() const {
      return params_.speed_safety_enable;
    }
    Mode mode() const {
      return mode_;
    }
    const SpeedSafety& safety() const {
      return safety_;
    }
    const CommandWatchdog& watchdog() const {
      return watchdog_;
    }

  private:
    CarlaControl brake_hold_now();
    void log(
      LogLevel level, std::string text, double throttle_s = 0.0,
      std::string key = "");
    std::optional<CarlaControl> update_speed_safety(
      const std::vector<double>& wheel_omega,
      const std::vector<double>& wheel_radius, std::optional<double> now_s);
    std::string est_text(double now_s) const;
    std::string safety_reason_text(double now_s) const;
    void maybe_log_summary(double now_s);

    AdapterParams params_;
    float delta_f_max_;
    float delta_r_max_;
    CommandWatchdog watchdog_;
    SpeedSafety safety_;
    std::string clock_text_;  // "sim" | "wall"

    std::optional<CarlaControl> last_;  // last received command
    Mode mode_ = Mode::INITIAL;
    double hold_since_s_ = 0.0;
    long n_cmd_ = 0, n_dropped_ = 0, n_hold_ = 0;
    long n_overridden_ = 0;  // commands overridden by the speed safety
    long n_wheel_speed_bad_ = 0;
    std::optional<double> summary_last_s_;
    std::vector<LogRecord> logs_;
  };

  const char* to_string(AdapterCore::Mode mode);

}  // namespace snu_taxi_lower_controller
