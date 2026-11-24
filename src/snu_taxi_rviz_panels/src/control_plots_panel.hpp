// control_plots_panel.hpp — 주행 모니터 패널: 조향 / 속도·페달 / 위치추정 오차 롤링 플랏.
//
// 세 플랏은 같은 시간축(최근 window_s 초, RViz 노드 시계 = sim time)을 쓴다.
//   1) 조향각 [deg]  실측 = /carla/<ego>/wheel_odometry 바퀴각 (FL, FR, RL, RR) → 전/후 축 등가각
//                    atan(0.5 (tan 좌 + tan 우)).
//                    목표 = actuation 명령 /control/<ego>/command (delta_f, delta_r). 그 토픽이
//                           없으면 어댑터가 CARLA 에 보낸 /carla/<ego>/vehicle_control_cmd 를
//                           바퀴각으로 역환산 (-steer·δmax, carla_control_adapter 매핑의 역).
//   2) 속도 [m/s]    실제 = GT /carla/<ego>/vehicle_status.velocity, est = /localization/<ego>/odometry,
//                    목표 = actuation 속도 기준 ControlCommand.v_target.
//      페달 [%]      CARLA 가 실제 적용한 throttle(위) / brake(아래) — vehicle_status.control.
//   3) 위치추정 오차  est − GT: est 표본 시각에 GT 를 보간해 GT 진행 방향 기준으로 나눈다
//                    (종 = 앞 +, 횡 = 왼쪽 +, yaw = est − GT). 머리줄에 누적 xy rms.
//                    GT localization 에서는 0 근처 — 다른 추정기를 붙였을 때 쓴다.
// 시각: 측정·명령 메시지는 header.stamp (sim). 구독은 RViz 화면 갱신(Frame Rate)과 무관하게
//       전용 스레드에서 처리한다.
// 조작: 마우스를 올리면 그 시각의 값, 왼쪽 클릭 = 일시정지/재개, 우클릭 = 시간 창.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <QElapsedTimer>
#include <QPoint>
#include <QString>
#include <QWidget>

#include <builtin_interfaces/msg/time.hpp>
#include <carla_msgs/msg/carla_ego_vehicle_control.hpp>
#include <carla_msgs/msg/carla_ego_vehicle_status.hpp>
#include <carla_msgs/msg/carla_wheel_odometry.hpp>
#include <snu_taxi_control_msgs/msg/control_command.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

class QTimer;

namespace snu_taxi_rviz_panels {

// (시각 [s], 값) 시계열. 시각 오름차순으로만 쌓는다 (역행 표본은 버림).
class Series {
public:
  struct Sample {
    double t;
    double v;
  };
  void push(double t, double v);
  void trimBefore(double t);
  void clear() { d_.clear(); }
  bool empty() const { return d_.empty(); }
  const std::deque<Sample>& samples() const { return d_; }
  // 시각 t 의 값 = t 이전(포함) 마지막 표본. 그 표본이 hold 초보다 오래됐으면 false.
  bool at(double t, double hold, double* v) const;
  // [t0, t1] 안에 표본이 하나라도 있나.
  bool anyIn(double t0, double t1) const;

private:
  std::deque<Sample> d_;
};

enum Sig : int {
  kSteerFReal,
  kSteerRReal,  // 실측 축 등가각 [deg]
  kSteerFCmd,
  kSteerRCmd,   // actuation 명령 [deg]
  kSteerFCarla,
  kSteerRCarla,  // CARLA 명령 역환산 [deg]
  kVReal,        // GT 속도 [m/s]
  kVEst,         // est 속도 [m/s]
  kVTarget,      // actuation 속도 기준 [m/s] (ControlCommand.v_target)
  kThrottle,
  kBrake,        // CARLA 적용 페달 [%]
  kHandBrake,    // 0 / 1
  kLocAlong,
  kLocCross,
  kLocYaw,     // 위치추정 오차 est − GT [cm, cm, deg]
  kSigCount
};

// 자세 표본 (map): 시각 [s], 위치 [m], yaw [rad].
struct PoseSample {
  double t, x, y, z, yaw;
};
// 위치추정 오차 est − GT. GT 는 a, b (a.t <= est.t <= b.t) 사이 보간, 두 표본 간격이
// max_gap 을 넘으면 false. 종/횡은 GT yaw 기준 (앞 +, 왼쪽 +), yaw = wrap(est − GT).
struct LocErr {
  double along_m = 0.0;
  double cross_m = 0.0;
  double yaw_rad = 0.0;
};
bool localizationError(const PoseSample& a, const PoseSample& b, const PoseSample& est,
                       double max_gap, LocErr* out);
// 바퀴각 (FL, FR, RL, RR; 좌+) → 전/후 축 등가각 [rad] = atan(0.5 (tan 좌 + tan 우)).
// 4개가 아니거나 비유한·|각|>=90° 면 false.
bool axleSteerFromWheels(const std::vector<double>& wheels, double* df,
                         double* dr);
// CARLA 명령 (steer, rear_steer; 우+) → 바퀴각 [rad] = -cmd·delta_max.
void wheelSteerFromCommand(double steer, double rear_steer, double df_max, double dr_max,
                           double* df, double* dr);

// 플랏을 그리는 캔버스. 표본은 아무 스레드에서나 push (내부 mutex).
class PlotCanvas : public QWidget {
  Q_OBJECT
public:
  explicit PlotCanvas(QWidget* parent = nullptr);
  QSize sizeHint() const override { return {900, 470}; }

  void push(int sig, double t, double v);
  // 위치추정 오차 한 표본 (세 시계열 + 누적 xy rms).
  void pushLoc(double t, const LocErr& e);
  void setNow(double t);
  void clearAll();

  double windowSec() const { return window_s_; }
  void setWindowSec(double s);
  void setEgo(const QString& ego) { ego_ = ego; }

Q_SIGNALS:
  void settingsChanged();

protected:
  void paintEvent(QPaintEvent*) override;
  void mouseMoveEvent(QMouseEvent* e) override;
  void mousePressEvent(QMouseEvent* e) override;
  void mouseReleaseEvent(QMouseEvent* e) override;
  void leaveEvent(QEvent*) override;
  void contextMenuEvent(QContextMenuEvent* e) override;

private:
  // y 범위 자동 조정: 넓힐 땐 즉시, 좁힐 땐 필요 범위가 0.7 배 이하로 2 s 머물 때만.
  struct AutoRange {
    double bound;
    qint64 low_since_ms = -1;
  };
  struct LegendItem {
    QString name;
    QColor color;
    int style;  // 0 실선, 1 점선(긴), 2 점선(짧은), 3 채움 사각, 4 묶음 이름(글자만)
    QString value;
    QString value_template;  // 값 칸 폭 고정용
    bool active;
  };

  double plotLeft() const;
  double plotRight() const;
  // 범례 전체 폭과, 제목 줄에 다 들어가는지 (1) 아니면 범례를 둘째 줄로 내릴지 (2).
  double legendWidth(const std::vector<LegendItem>& items) const;
  int headerLines(const QString& title, const QString& subtitle,
                  const std::vector<LegendItem>& items, double reserve_right) const;
  // 일시정지 중이면 보이는 구간은 지우지 않는다.
  double trimCut(double t) const;
  void togglePause();
  double timeToX(double t, double t0) const;
  void updateRange(AutoRange* r, double need, double lo, double hi);
  void drawChartFrame(QPainter& p, const QRectF& chart, const QString& title,
                      const QString& subtitle, const std::vector<LegendItem>& items,
                      const QRectF& plot, double reserve_right, int lines);
  void drawGrid(QPainter& p, const QRectF& plot, double t0, double lo, double hi,
                const std::vector<double>& ticks, bool label_left,
                const QColor& label_color, const QString& unit_suffix,
                bool zero_line, bool abs_labels = false);
  // mark_clipped: 범위를 넘는 표본을 위/아래 가장자리에 작은 삼각형으로 표시.
  void drawSeries(QPainter& p, const Series& s, const QRectF& plot, double t0,
                  double t1, double lo, double hi, const QPen& pen, double max_gap,
                  bool mark_clipped = false);
  void drawStepArea(QPainter& p, const Series& s, const QRectF& plot, double t0,
                    double t1, double lo, double hi, double sign,
                    const QColor& fill, const QColor& edge, double max_gap);
  void drawEmptyNote(QPainter& p, const QRectF& plot, const QString& text);
  QString valueText(const Series& s, double t, double hold, const char* fmt,
                    double scale = 1.0) const;

  std::mutex mu_;
  std::array<Series, kSigCount> sig_;
  double now_ = 0.0;
  double keep_s_ = 130.0;  // 버퍼 보관 [s] (시간 창 최대 60 s + 일시정지 여유)

  double window_s_ = 20.0;
  bool paused_ = false;
  double pause_t_ = 0.0;
  bool hover_ = false;
  double hover_x_ = 0.0;
  QPoint press_pos_;
  bool press_valid_ = false;
  QString ego_ = "ego_vehicle";

  AutoRange r_steer_{10.0};
  AutoRange r_vel_{4.0};
  AutoRange r_loc_cm_{10.0};
  AutoRange r_loc_deg_{1.0};
  double loc_sq_sum_ = 0.0;  // 누적 (dx² + dy²) [m²]
  long loc_n_ = 0;
  QElapsedTimer clock_;
};

class ControlPlotsPanel : public rviz_common::Panel {
  Q_OBJECT
public:
  explicit ControlPlotsPanel(QWidget* parent = nullptr);
  ~ControlPlotsPanel() override;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config& config) override;

private Q_SLOTS:
  void onTick();

private:
  void subscribe();
  double nowSec() const;
  // 측정 메시지 stamp [s]. 0 이거나 지금과 2 s 넘게 어긋나면 now.
  double stampOr(const builtin_interfaces::msg::Time& st, double now) const;
  // 명령 메시지 시각: stamp 가 '방금'(now 기준 -0.05..0.15 s)일 때만 stamp, 아니면 받은 시각.
  double cmdStamp(const builtin_interfaces::msg::Time& st, double now) const;
  // est 표본을 GT 버퍼로 짝지어 위치추정 오차를 낸다 (GT 가 est 시각을 지나야 처리).
  void drainLoc();

  PlotCanvas* canvas_ = nullptr;
  QTimer* timer_ = nullptr;
  std::string ego_ = "ego_vehicle";
  // 조향 한계 (snu_taxi_ad_params.yaml 의 vehicle_delta_*_max_deg; 기본값 = zoox).
  // RViz 설정 파일에서 바꾼다.
  std::atomic<double> df_max_deg_{30.0};
  std::atomic<double> dr_max_deg_{30.0};
  double last_now_ = 0.0;

  rclcpp::Node::SharedPtr node_;
  // RViz 실행기는 화면 한 프레임에 구독당 메시지 1개만 꺼낸다 (Frame Rate 12 면 20 Hz 토픽이
  // 빠지고 늦는다). 그래서 패널 구독은 자동 등록되지 않는 콜백 그룹 + 자체 실행기 스레드로 돈다.
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::atomic<bool> stop_{false};
  std::mutex loc_mu_;
  std::deque<PoseSample> gt_buf_;       // GT 최근 2 s
  std::deque<PoseSample> est_pending_;  // GT 를 기다리는 est

  rclcpp::Subscription<carla_msgs::msg::CarlaWheelOdometry>::SharedPtr wheel_sub_;
  rclcpp::Subscription<carla_msgs::msg::CarlaEgoVehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<carla_msgs::msg::CarlaEgoVehicleControl>::SharedPtr vcmd_sub_;
  rclcpp::Subscription<snu_taxi_control_msgs::msg::ControlCommand>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gt_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr est_sub_;
};

}  // namespace snu_taxi_rviz_panels
