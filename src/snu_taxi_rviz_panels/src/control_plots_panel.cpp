#include "control_plots_panel.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <iterator>

#include <QAction>
#include <QContextMenuEvent>
#include <QFontMetricsF>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QTimer>
#include <QVBoxLayout>

#include <rclcpp/executors/single_threaded_executor.hpp>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/config.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace snu_taxi_rviz_panels {

namespace {

constexpr double kRad2Deg = 180.0 / M_PI;

// ── 색 (어두운 배경) ─────────────────────────────────────────────────────────
const QColor cBg(0x17, 0x19, 0x1d);
const QColor cPlotBg(0x1f, 0x22, 0x27);
const QColor cGrid(0x2f, 0x33, 0x3a);
const QColor cZero(0x5c, 0x63, 0x6e);
const QColor cTick(0x93, 0x9b, 0xa6);
const QColor cTitle(0xec, 0xef, 0xf3);
const QColor cLegendName(0xb4, 0xbb, 0xc5);
const QColor cLegendValue(0xf6, 0xf7, 0xf9);
const QColor cMuted(0x74, 0x7b, 0x86);
const QColor cFront(0x4f, 0xc3, 0xf7);
const QColor cRear(0xff, 0xb7, 0x4d);
const QColor cVReal(0x81, 0xc7, 0x84);
const QColor cVRef(0xff, 0xee, 0x58);
const QColor cVEst(0xce, 0x93, 0xd8);
const QColor cThr(0x4c, 0xaf, 0x50);
const QColor cBrk(0xef, 0x53, 0x50);
const QColor cHandBrake(0xc6, 0x28, 0x28);
const QColor cErrAlong(0xf0, 0x62, 0x92);
const QColor cErrLat(0x4d, 0xd0, 0xe1);
const QColor cErrYaw(0xd4, 0xe1, 0x57);
const QColor cPause(0xff, 0xb3, 0x00);

// 레이아웃 [px]
constexpr double kAxisW = 56.0;     // 좌/우 눈금 글자 폭
constexpr double kHeaderH = 26.0;   // 플랏 제목·범례 줄
constexpr double kTimeAxisH = 20.0;
constexpr double kChartGap = 10.0;
constexpr double kTop = 4.0;

// 선이 끊긴 것으로 볼 표본 간격 [s]
constexpr double kGapFast = 0.6;  // 10-20 Hz 신호
constexpr double kGapSlow = 1.2;  // est (약 4 Hz)
constexpr double kHold = 1.0;     // 범례 값: 이보다 오래된 표본은 '—'

double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

double yawOf(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// x 이상인 가장 작은 {1,2,3,4,5,6,8}·10^k.
double niceCeil(double x) {
  if (!(x > 0.0)) return 1.0;
  const double e = std::floor(std::log10(x));
  const double base = std::pow(10.0, e);
  for (double m : {1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0}) {
    if (m * base >= x * (1.0 - 1e-9)) return m * base;
  }
  return 10.0 * base;
}

QString minusSign(QString s) { return s.replace('-', QChar(0x2212)); }

QString tickText(double v) {
  if (std::fabs(v) < 1e-9) v = 0.0;
  int dec = 2;
  if (std::fabs(v - std::round(v)) < 1e-6) {
    dec = 0;
  } else if (std::fabs(v * 10.0 - std::round(v * 10.0)) < 1e-6) {
    dec = 1;
  }
  return minusSign(QString::number(v, 'f', dec));
}

// 여러 시계열의 [t0, t1] 안 |값| 중 q 분위수 (표본이 적으면 최댓값). 한두 표본짜리 튐이
// 축을 키워 평소 값을 납작하게 만들지 않게 한다.
double robustAbsIn(std::initializer_list<const Series*> ss, double t0, double t1, double q) {
  std::vector<double> v;
  for (const Series* s : ss) {
    for (const auto& p : s->samples()) {
      if (p.t < t0) continue;
      if (p.t > t1) break;
      v.push_back(std::fabs(p.v));
    }
  }
  if (v.empty()) return 0.0;
  if (v.size() < 20) return *std::max_element(v.begin(), v.end());
  const size_t k = std::min(v.size() - 1, static_cast<size_t>(q * static_cast<double>(v.size())));
  std::nth_element(v.begin(), v.begin() + k, v.end());
  return v[k];
}

double maxAbsIn(const Series& s, double t0, double t1) {
  double m = 0.0;
  for (const auto& p : s.samples()) {
    if (p.t < t0) continue;
    if (p.t > t1) break;
    m = std::max(m, std::fabs(p.v));
  }
  return m;
}

QFont makeFont(int px, bool bold = false) {
  QFont f(QStringLiteral("Noto Sans CJK KR"));
  f.setPixelSize(px);
  f.setBold(bold);
  return f;
}

}  // namespace

// ── Series ──────────────────────────────────────────────────────────────────

void Series::push(double t, double v) {
  if (!std::isfinite(t) || !std::isfinite(v)) return;
  if (!d_.empty()) {
    if (t < d_.back().t) return;  // 역행 표본
    if (t == d_.back().t) {       // 같은 tick 에 또 오면 최신 값으로
      d_.back().v = v;
      return;
    }
  }
  d_.push_back({t, v});
}

void Series::trimBefore(double t) {
  while (!d_.empty() && d_.front().t < t) d_.pop_front();
}

bool Series::at(double t, double hold, double* v) const {
  auto it = std::upper_bound(
      d_.begin(), d_.end(), t,
      [](double tt, const Sample& s) { return tt < s.t; });
  if (it == d_.begin()) return false;
  --it;
  if (t - it->t > hold) return false;
  *v = it->v;
  return true;
}

bool Series::anyIn(double t0, double t1) const {
  auto it = std::lower_bound(
      d_.begin(), d_.end(), t0,
      [](const Sample& s, double tt) { return s.t < tt; });
  return it != d_.end() && it->t <= t1;
}

// ── 계산 ────────────────────────────────────────────────────────────────────

bool localizationError(const PoseSample& a, const PoseSample& b, const PoseSample& est,
                       double max_gap, LocErr* out) {
  if (!(b.t >= a.t) || b.t - a.t > max_gap) return false;
  const double s = b.t > a.t ? (est.t - a.t) / (b.t - a.t) : 0.0;
  const double gx = a.x + s * (b.x - a.x);
  const double gy = a.y + s * (b.y - a.y);
  const double gyaw = a.yaw + s * wrapAngle(b.yaw - a.yaw);
  const double dx = est.x - gx;
  const double dy = est.y - gy;
  const double c = std::cos(gyaw);
  const double sn = std::sin(gyaw);
  out->along_m = c * dx + sn * dy;
  out->cross_m = -sn * dx + c * dy;
  out->yaw_rad = wrapAngle(est.yaw - gyaw);
  return std::isfinite(out->along_m) && std::isfinite(out->cross_m) &&
         std::isfinite(out->yaw_rad);
}

bool axleSteerFromWheels(const std::vector<double>& w, double* df,
                         double* dr) {
  if (w.size() != 4) return false;
  for (double a : w) {
    if (!std::isfinite(a) || std::fabs(a) >= 0.5 * M_PI) return false;
  }
  *df = std::atan(0.5 * (std::tan(w[0]) + std::tan(w[1])));
  *dr = std::atan(0.5 * (std::tan(w[2]) + std::tan(w[3])));
  return true;
}

void wheelSteerFromCommand(double steer, double rear_steer, double df_max, double dr_max,
                           double* df, double* dr) {
  *df = -steer * df_max;
  *dr = -rear_steer * dr_max;
}

// ── PlotCanvas ──────────────────────────────────────────────────────────────

PlotCanvas::PlotCanvas(QWidget* parent) : QWidget(parent) {
  setMouseTracking(true);
  setMinimumSize(320, 320);
  setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);
  setAttribute(Qt::WA_OpaquePaintEvent);
  clock_.start();
}

void PlotCanvas::push(int sig, double t, double v) {
  if (sig < 0 || sig >= kSigCount) return;
  std::lock_guard<std::mutex> lk(mu_);
  Series& s = sig_[sig];
  s.push(t, v);
  const double cut = trimCut(t);
  if (!s.empty() && s.samples().front().t < cut) s.trimBefore(cut);
}

double PlotCanvas::trimCut(double t) const {
  double cut = t - keep_s_;
  if (paused_) cut = std::min(cut, pause_t_ - window_s_ - 1.0);
  return cut;
}

void PlotCanvas::togglePause() {
  {
    std::lock_guard<std::mutex> lk(mu_);
    paused_ = !paused_;
    if (paused_) pause_t_ = now_;
  }
  update();
}

void PlotCanvas::pushLoc(double t, const LocErr& e) {
  std::lock_guard<std::mutex> lk(mu_);
  const double vals[3] = {100.0 * e.along_m, 100.0 * e.cross_m, kRad2Deg * e.yaw_rad};
  for (int k = 0; k < 3; ++k) {
    Series& s = sig_[kLocAlong + k];
    s.push(t, vals[k]);
    const double cut = trimCut(t);
    if (!s.empty() && s.samples().front().t < cut) s.trimBefore(cut);
  }
  loc_sq_sum_ += e.along_m * e.along_m + e.cross_m * e.cross_m;
  ++loc_n_;
}

void PlotCanvas::setNow(double t) {
  std::lock_guard<std::mutex> lk(mu_);
  now_ = t;
}

void PlotCanvas::clearAll() {
  std::lock_guard<std::mutex> lk(mu_);
  for (auto& s : sig_) s.clear();
  loc_sq_sum_ = 0.0;
  loc_n_ = 0;
  paused_ = false;
}

void PlotCanvas::setWindowSec(double s) {
  {
    std::lock_guard<std::mutex> lk(mu_);
    window_s_ = std::clamp(s, 5.0, 120.0);
  }
  update();
}

double PlotCanvas::plotLeft() const { return kAxisW; }
double PlotCanvas::plotRight() const { return std::max(kAxisW + 10.0, width() - kAxisW); }

double PlotCanvas::timeToX(double t, double t0) const {
  return plotLeft() + (t - t0) / window_s_ * (plotRight() - plotLeft());
}

void PlotCanvas::updateRange(AutoRange* r, double need, double lo, double hi) {
  need = std::clamp(niceCeil(std::max(need, lo)), lo, hi);
  const qint64 ms = clock_.elapsed();
  if (need > r->bound * (1.0 + 1e-9)) {
    r->bound = need;
    r->low_since_ms = -1;
  } else if (need <= 0.7 * r->bound * (1.0 + 1e-9)) {
    if (r->low_since_ms < 0) {
      r->low_since_ms = ms;
    } else if (ms - r->low_since_ms > 2000) {
      r->bound = need;
      r->low_since_ms = -1;
    }
  } else {
    r->low_since_ms = -1;
  }
}

QString PlotCanvas::valueText(const Series& s, double t, double hold,
                              const char* fmt, double scale) const {
  double v = 0.0;
  if (!s.at(t, hold, &v)) return QStringLiteral("—");
  QString txt = QString::asprintf(fmt, v * scale);
  // 표시 자릿수에서 0 이면 부호를 뗀다 ('−0.0°' 대신 '0.0°')
  bool nonzero = false;
  for (const QChar ch : txt) {
    if (ch >= '1' && ch <= '9') {
      nonzero = true;
      break;
    }
  }
  if (!nonzero && (txt.startsWith('+') || txt.startsWith('-'))) txt.remove(0, 1);
  return minusSign(txt);
}

double PlotCanvas::legendWidth(const std::vector<LegendItem>& items) const {
  const QFontMetricsF m_name(makeFont(13)), m_val(makeFont(13, true)),
      m_group(makeFont(13, true));
  double full = 0.0;
  bool first = true;
  for (const auto& it : items) {
    if (it.style == 4) {
      full += (first ? 0.0 : 10.0) + m_group.horizontalAdvance(it.name) + 8.0;
    } else {
      full += 22.0 + m_name.horizontalAdvance(it.name) + 5.0 +
              m_val.horizontalAdvance(it.value_template) + 14.0;
    }
    first = false;
  }
  return full;
}

int PlotCanvas::headerLines(const QString& title, const QString& subtitle,
                            const std::vector<LegendItem>& items,
                            double reserve_right) const {
  const QFontMetricsF m_title(makeFont(14, true)), m_sub(makeFont(12));
  const double x = 10.0 + m_title.horizontalAdvance(title) + 6.0 +
                   m_sub.horizontalAdvance(subtitle) + 18.0;
  return x + legendWidth(items) <= width() - 8.0 - reserve_right ? 1 : 2;
}

void PlotCanvas::drawChartFrame(QPainter& p, const QRectF& chart,
                                const QString& title, const QString& subtitle,
                                const std::vector<LegendItem>& items,
                                const QRectF& plot, double reserve_right, int lines) {
  // 플랏 바탕
  p.setPen(Qt::NoPen);
  p.setBrush(cPlotBg);
  p.drawRoundedRect(plot.adjusted(-2, -2, 2, 2), 4, 4);

  const QFont f_title = makeFont(14, true);
  const QFont f_sub = makeFont(12);
  const QFont f_name = makeFont(13);
  const QFont f_val = makeFont(13, true);
  const QFont f_group = makeFont(13, true);
  const QFontMetricsF m_title(f_title), m_sub(f_sub), m_name(f_name), m_val(f_val),
      m_group(f_group);
  const double base1 = chart.top() + 17.0;

  double x = 10.0;
  p.setFont(f_title);
  p.setPen(cTitle);
  p.drawText(QPointF(x, base1), title);
  x += m_title.horizontalAdvance(title) + 6.0;
  if (!subtitle.isEmpty()) {
    p.setFont(f_sub);
    p.setPen(cMuted);
    p.drawText(QPointF(x, base1), subtitle);
    x += m_sub.horizontalAdvance(subtitle);
  }
  x += 18.0;

  // 범례: 제목 줄에 들어가면 그 뒤에, 아니면 둘째 줄. 그래도 넘치면 이름 없이 색 + 값만.
  double base = base1;
  double limit = width() - 8.0 - reserve_right;
  if (lines >= 2) {
    x = 10.0;
    base = base1 + 20.0;
    limit = width() - 8.0;
  }
  const bool compact = x + legendWidth(items) > limit;

  bool first = true;
  for (const auto& it : items) {
    const QColor col = it.active ? it.color : cMuted;
    const double sy = base - 4.5;
    if (it.style == 4) {  // 묶음 이름 (예: 전륜) — 앞 묶음과 간격
      if (!first) x += 10.0;
      p.setFont(f_group);
      p.setPen(col);
      p.drawText(QPointF(x, base), it.name);
      x += m_group.horizontalAdvance(it.name) + 8.0;
      first = false;
      continue;
    }
    first = false;
    if (it.style == 3) {
      QColor fill = col;
      fill.setAlpha(it.active ? 200 : 110);
      p.setPen(Qt::NoPen);
      p.setBrush(fill);
      p.drawRoundedRect(QRectF(x + 3.0, sy - 5.5, 12.0, 11.0), 2, 2);
    } else {
      QPen pen(col, 2.4);
      pen.setCapStyle(Qt::FlatCap);
      if (it.style == 1) pen.setDashPattern({2.4, 1.5});
      if (it.style == 2) {
        pen.setCapStyle(Qt::RoundCap);
        pen.setDashPattern({0.01, 2.0});
      }
      p.setPen(pen);
      p.drawLine(QPointF(x, sy), QPointF(x + 18.0, sy));
    }
    x += 22.0;
    if (!compact) {
      p.setFont(f_name);
      p.setPen(it.active ? cLegendName : cMuted);
      p.drawText(QPointF(x, base), it.name);
      x += m_name.horizontalAdvance(it.name) + 5.0;
    }
    const double vw = m_val.horizontalAdvance(it.value_template);
    p.setFont(f_val);
    p.setPen(it.active ? cLegendValue : cMuted);
    p.drawText(QRectF(x, base - 14.0, vw, 18.0), Qt::AlignRight | Qt::AlignVCenter,
               it.value);
    x += vw + 14.0;
  }
}

void PlotCanvas::drawGrid(QPainter& p, const QRectF& plot, double t0, double lo,
                          double hi, const std::vector<double>& ticks,
                          bool label_left, const QColor& label_color,
                          const QString& unit_suffix, bool zero_line,
                          bool abs_labels) {
  (void)t0;
  const QFont f_tick = makeFont(12);
  p.setFont(f_tick);
  for (double v : ticks) {
    const double y = plot.bottom() - (v - lo) / (hi - lo) * plot.height();
    const bool is_zero = zero_line && std::fabs(v) < 1e-9;
    p.setPen(QPen(is_zero ? cZero : cGrid, is_zero ? 1.3 : 1.0));
    p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y));
    p.setPen(label_color);
    const QString txt = tickText(abs_labels ? std::fabs(v) : v) + unit_suffix;
    if (label_left) {
      p.drawText(QRectF(0, y - 8, plot.left() - 7.0, 16),
                 Qt::AlignRight | Qt::AlignVCenter, txt);
    } else {
      p.drawText(QRectF(plot.right() + 7.0, y - 8, kAxisW - 8.0, 16),
                 Qt::AlignLeft | Qt::AlignVCenter, txt);
    }
  }
}

void PlotCanvas::drawSeries(QPainter& p, const Series& s, const QRectF& plot,
                            double t0, double t1, double lo, double hi,
                            const QPen& pen, double max_gap, bool mark_clipped) {
  const auto& d = s.samples();
  if (d.empty()) return;
  auto it = std::lower_bound(
      d.begin(), d.end(), t0 - max_gap,
      [](const Series::Sample& a, double tt) { return a.t < tt; });
  QPainterPath path;
  bool open = false;
  double prev_t = 0.0;
  for (; it != d.end(); ++it) {
    if (it->t > t1 + max_gap) break;
    const QPointF pt(timeToX(it->t, t0),
                     plot.bottom() - (it->v - lo) / (hi - lo) * plot.height());
    if (!open || it->t - prev_t > max_gap) {
      path.moveTo(pt);
      open = true;
    } else {
      path.lineTo(pt);
    }
    prev_t = it->t;
  }
  p.save();
  p.setClipRect(plot.adjusted(0, -1, 0, 1));
  p.setPen(pen);
  p.setBrush(Qt::NoBrush);
  p.drawPath(path);
  p.restore();
  if (!mark_clipped) return;
  // 범위 밖 표본: 가장자리 안쪽에 꼭짓점이 바깥을 향한 작은 삼각형 (같은 x 에 겹치면 하나만)
  p.save();
  p.setPen(Qt::NoPen);
  p.setBrush(pen.color());
  double last_x = -1e9;
  for (auto jt = std::lower_bound(d.begin(), d.end(), t0,
                                  [](const Series::Sample& a, double tt) { return a.t < tt; });
       jt != d.end() && jt->t <= t1; ++jt) {
    if (jt->v <= hi && jt->v >= lo) continue;
    const double x = timeToX(jt->t, t0);
    if (x - last_x < 5.0) continue;
    last_x = x;
    const bool up = jt->v > hi;
    const double ye = up ? plot.top() + 1.0 : plot.bottom() - 1.0;
    const double yb = up ? ye + 6.0 : ye - 6.0;
    const QPointF tri[3] = {QPointF(x, ye), QPointF(x - 4.0, yb), QPointF(x + 4.0, yb)};
    p.drawPolygon(tri, 3);
  }
  p.restore();
}

void PlotCanvas::drawStepArea(QPainter& p, const Series& s, const QRectF& plot,
                              double t0, double t1, double lo, double hi,
                              double sign, const QColor& fill,
                              const QColor& edge, double max_gap) {
  const auto& d = s.samples();
  if (d.empty()) return;
  auto Y = [&](double v) {
    return plot.bottom() - (sign * v - lo) / (hi - lo) * plot.height();
  };
  const double y0 = Y(0.0);
  auto it = std::lower_bound(
      d.begin(), d.end(), t0 - max_gap,
      [](const Series::Sample& a, double tt) { return a.t < tt; });
  QPainterPath area;
  QPainterPath line;
  bool open = false;
  double prev_t = 0.0;
  double prev_v = 0.0;
  auto close_at = [&](double t_end) {
    const double xe = timeToX(t_end, t0);
    area.lineTo(xe, Y(prev_v));
    line.lineTo(xe, Y(prev_v));
    area.lineTo(xe, y0);
    area.closeSubpath();
  };
  for (; it != d.end(); ++it) {
    if (it->t > t1) break;
    const double x = timeToX(it->t, t0);
    if (open && it->t - prev_t > max_gap) {
      close_at(prev_t + 0.1);
      open = false;
    }
    if (!open) {
      area.moveTo(x, y0);
      area.lineTo(x, Y(it->v));
      line.moveTo(x, Y(it->v));
      open = true;
    } else {
      area.lineTo(x, Y(prev_v));
      area.lineTo(x, Y(it->v));
      line.lineTo(x, Y(prev_v));
      line.lineTo(x, Y(it->v));
    }
    prev_t = it->t;
    prev_v = it->v;
  }
  if (open) close_at(std::min(t1, prev_t + max_gap));
  p.save();
  p.setClipRect(plot);
  p.fillPath(area, fill);
  QPen pen(edge, 1.3);
  pen.setJoinStyle(Qt::MiterJoin);
  p.strokePath(line, pen);
  p.restore();
}

void PlotCanvas::drawEmptyNote(QPainter& p, const QRectF& plot,
                               const QString& text) {
  p.setFont(makeFont(13));
  p.setPen(cMuted);
  p.drawText(plot.adjusted(8, 0, -8, 0), Qt::AlignCenter | Qt::TextWordWrap, text);
}

void PlotCanvas::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing, true);
  p.setRenderHint(QPainter::TextAntialiasing, true);
  p.fillRect(rect(), cBg);

  std::lock_guard<std::mutex> lk(mu_);
  const double t1 = paused_ ? pause_t_ : now_;
  const double t0 = t1 - window_s_;
  const double W = width();
  const double H = height();
  const double avail = std::max(120.0, H - kTop - kTimeAxisH - 2.0 * kChartGap);
  const double unit = avail / 3.25;  // 높이 비율 1 : 1.25 : 1
  const QRectF c1(0, kTop, W, unit);
  const QRectF c2(0, c1.bottom() + kChartGap, W, 1.25 * unit);
  const QRectF c3(0, c2.bottom() + kChartGap, W, unit);
  // 머리줄이 두 줄이면 플랏 칸이 20 px 줄어든다.
  auto plotOf = [&](const QRectF& c, int lines) {
    const double hh = kHeaderH + (lines >= 2 ? 20.0 : 0.0);
    return QRectF(plotLeft(), c.top() + hh, plotRight() - plotLeft(),
                  std::max(10.0, c.height() - hh));
  };
  QRectF p1, p2, p3;
  const double xl = plotLeft();
  const double xr = plotRight();
  const bool hovering = hover_ && hover_x_ >= xl && hover_x_ <= xr;
  const double tq = hovering ? t0 + (hover_x_ - xl) / std::max(1.0, xr - xl) * window_s_ : t1;
  const bool have_clock = now_ > 0.0;

  // 시간 격자 간격
  double tstep = 5.0;
  if (window_s_ <= 12.0) tstep = 2.0;
  else if (window_s_ > 40.0) tstep = 10.0;
  auto drawTimeGrid = [&](const QRectF& plot) {
    p.setPen(QPen(cGrid, 1.0));
    for (double k = 0.0; k <= window_s_ + 1e-9; k += tstep) {
      const double x = timeToX(t1 - k, t0);
      p.drawLine(QPointF(x, plot.top()), QPointF(x, plot.bottom()));
    }
  };

  // ── 1) 조향각 ─────────────────────────────────────────────────────────────
  {
    const bool cmd = sig_[kSteerFCmd].anyIn(t0, t1);
    const Series& f_des = sig_[cmd ? kSteerFCmd : kSteerFCarla];
    const Series& r_des = sig_[cmd ? kSteerRCmd : kSteerRCarla];
    const Series& f_real = sig_[kSteerFReal];
    const Series& r_real = sig_[kSteerRReal];
    const double need = 1.15 * std::max({maxAbsIn(f_des, t0, t1), maxAbsIn(r_des, t0, t1),
                                         maxAbsIn(f_real, t0, t1), maxAbsIn(r_real, t0, t1)});
    updateRange(&r_steer_, need, 5.0, 40.0);
    const double B = r_steer_.bound;

    const bool f_on = f_real.anyIn(t0, t1) || f_des.anyIn(t0, t1);
    const bool r_on = r_real.anyIn(t0, t1) || r_des.anyIn(t0, t1);
    std::vector<LegendItem> items = {
        {"전륜", cFront, 4, "", "", f_on},
        {"실측", cFront, 0, valueText(f_real, tq, kHold, "%+.1f°"), "−00.0°",
         f_real.anyIn(t0, t1)},
        {"목표", cFront, 1, valueText(f_des, tq, kHold, "%+.1f°"), "−00.0°",
         f_des.anyIn(t0, t1)},
        {"후륜", cRear, 4, "", "", r_on},
        {"실측", cRear, 0, valueText(r_real, tq, kHold, "%+.1f°"), "−00.0°",
         r_real.anyIn(t0, t1)},
        {"목표", cRear, 1, valueText(r_des, tq, kHold, "%+.1f°"), "−00.0°",
         r_des.anyIn(t0, t1)},
    };
    const QString sub = cmd ? QStringLiteral("deg · 목표 = actuation 명령")
                            : QStringLiteral("deg · 목표 = CARLA 명령 (어댑터 출력)");
    const int lines = headerLines(QStringLiteral("조향각"), sub, items, 0.0);
    p1 = plotOf(c1, lines);
    drawChartFrame(p, c1, QStringLiteral("조향각"), sub, items, p1, 0.0, lines);
    const QRectF lp = p1;
    drawTimeGrid(lp);
    drawGrid(p, lp, t0, -B, B, {-B, -0.5 * B, 0.0, 0.5 * B, B}, true, cTick, "", true);

    QPen pr(cRear, 2.0);
    QPen pf(cFront, 2.0);
    QPen pr_d(cRear, 1.7);
    pr_d.setDashPattern({4.0, 2.6});
    QPen pf_d(cFront, 1.7);
    pf_d.setDashPattern({4.0, 2.6});
    drawSeries(p, r_des, lp, t0, t1, -B, B, pr_d, kGapFast);
    drawSeries(p, f_des, lp, t0, t1, -B, B, pf_d, kGapFast);
    drawSeries(p, r_real, lp, t0, t1, -B, B, pr, kGapFast);
    drawSeries(p, f_real, lp, t0, t1, -B, B, pf, kGapFast);

    if (!f_real.anyIn(t0, t1) && !f_des.anyIn(t0, t1)) {
      drawEmptyNote(p, lp, have_clock
          ? QStringLiteral("조향 데이터 대기 중 — /carla/%1/wheel_odometry").arg(ego_)
          : QStringLiteral("시뮬레이션 시계(/clock) 대기 중"));
    }
  }

  // ── 2) 속도 + 페달 ───────────────────────────────────────────────────────
  {
    const Series& v_ref = sig_[kVTarget];
    const Series& v_real = sig_[kVReal];
    const Series& v_est = sig_[kVEst];
    const double need = 1.15 * std::max({maxAbsIn(v_ref, t0, t1), maxAbsIn(v_real, t0, t1),
                                         maxAbsIn(v_est, t0, t1)});
    updateRange(&r_vel_, need, 1.0, 20.0);
    const double B = r_vel_.bound;

    std::vector<LegendItem> items = {
        {"실제", cVReal, 0, valueText(v_real, tq, kHold, "%.2f"), "00.00",
         v_real.anyIn(t0, t1)},
        {"목표", cVRef, 1, valueText(v_ref, tq, kHold, "%.2f"), "00.00",
         v_ref.anyIn(t0, t1)},
        {"est", cVEst, 2, valueText(v_est, tq, kHold, "%.2f"), "00.00",
         v_est.anyIn(t0, t1)},
        {"스로틀", cThr, 3, valueText(sig_[kThrottle], tq, kHold, "%.0f%%"), "100%",
         sig_[kThrottle].anyIn(t0, t1)},
        {"브레이크", cBrk, 3, valueText(sig_[kBrake], tq, kHold, "%.0f%%"), "100%",
         sig_[kBrake].anyIn(t0, t1)},
    };
    const QString sub = QStringLiteral("m/s · 목표 = actuation v_target · 실제 = GT");
    const int lines = headerLines(QStringLiteral("속도"), sub, items, 110.0);
    p2 = plotOf(c2, lines);
    drawChartFrame(p, c2, QStringLiteral("속도"), sub, items, p2, 110.0, lines);

    const double pedal_h = std::max(24.0, 0.34 * p2.height());
    const QRectF pv(p2.left(), p2.top(), p2.width(), p2.height() - pedal_h - 6.0);
    const QRectF pp(p2.left(), pv.bottom() + 6.0, p2.width(), pedal_h);
    // 두 칸 사이 구분
    p.setPen(QPen(cBg, 6.0));
    p.drawLine(QPointF(p2.left() - 2, pv.bottom() + 3.0),
               QPointF(p2.right() + 2, pv.bottom() + 3.0));

    drawTimeGrid(pv);
    drawGrid(p, pv, t0, 0.0, B, {0.5 * B, B}, true, cTick, "", false);
    QPen pe(cVEst, 1.8);
    pe.setCapStyle(Qt::RoundCap);
    pe.setDashPattern({0.01, 2.4});
    QPen pref(cVRef, 1.8);
    pref.setDashPattern({4.0, 2.6});
    drawSeries(p, v_est, pv, t0, t1, 0.0, B, pe, kGapSlow);
    drawSeries(p, v_ref, pv, t0, t1, 0.0, B, pref, kGapFast);
    drawSeries(p, v_real, pv, t0, t1, 0.0, B, QPen(cVReal, 2.1), kGapFast);

    drawTimeGrid(pp);
    drawGrid(p, pp, t0, -100.0, 100.0, {-100.0, 0.0, 100.0}, true, cTick, "", true, true);
    QColor thr_fill = cThr;
    thr_fill.setAlpha(120);
    QColor brk_fill = cBrk;
    brk_fill.setAlpha(120);
    drawStepArea(p, sig_[kThrottle], pp, t0, t1, -100.0, 100.0, +1.0, thr_fill, cThr,
                 kGapFast);
    drawStepArea(p, sig_[kBrake], pp, t0, t1, -100.0, 100.0, -1.0, brk_fill, cBrk,
                 kGapFast);
    // 핸드브레이크 구간: 페달 칸 아래 띠
    {
      const Series& hb = sig_[kHandBrake];
      auto it = std::lower_bound(
          hb.samples().begin(), hb.samples().end(), t0 - kHold,
          [](const Series::Sample& a, double tt) { return a.t < tt; });
      for (; it != hb.samples().end() && it->t <= t1; ++it) {
        if (it->v < 0.5) continue;
        const auto nx = std::next(it);
        double te = it->t + kGapFast;
        if (nx != hb.samples().end()) te = std::min(te, nx->t);
        const double xa = std::max(timeToX(it->t, t0), pp.left());
        const double xb = std::min(timeToX(std::min(te, t1), t0), pp.right());
        if (xb > xa) p.fillRect(QRectF(xa, pp.bottom() - 4.0, xb - xa + 0.6, 4.0), cHandBrake);
      }
    }
    p.setFont(makeFont(10));
    p.setPen(cMuted);
    p.drawText(QPointF(pp.left() + 6.0, pp.top() + 11.0), QStringLiteral("스로틀 ↑"));
    p.drawText(QPointF(pp.left() + 6.0, pp.bottom() - 4.0), QStringLiteral("브레이크 ↓"));

    double hb_now = 0.0;
    if (sig_[kHandBrake].at(tq, kHold, &hb_now) && hb_now > 0.5) {
      const QFont f = makeFont(12, true);
      const QString txt = QStringLiteral("핸드브레이크");
      const double w = QFontMetricsF(f).horizontalAdvance(txt) + 14.0;
      const QRectF chip(W - 8.0 - w, c2.top() + 2.0, w, 17.0);
      p.setPen(Qt::NoPen);
      p.setBrush(cHandBrake);
      p.drawRoundedRect(chip, 9.5, 9.5);
      p.setFont(f);
      p.setPen(Qt::white);
      p.drawText(chip, Qt::AlignCenter, txt);
    }
    if (!v_real.anyIn(t0, t1) && !v_ref.anyIn(t0, t1) && have_clock) {
      drawEmptyNote(p, pv, QStringLiteral("속도 데이터 대기 중 — /carla/%1/vehicle_status").arg(ego_));
    }
  }

  // ── 3) 위치추정 오차 (est − GT) ─────────────────────────────────────────
  {
    const Series& l_al = sig_[kLocAlong];
    const Series& l_cr = sig_[kLocCross];
    const Series& l_yaw = sig_[kLocYaw];
    updateRange(&r_loc_cm_, 1.15 * robustAbsIn({&l_al, &l_cr}, t0, t1, 0.98), 5.0, 2000.0);
    updateRange(&r_loc_deg_, 1.15 * robustAbsIn({&l_yaw}, t0, t1, 0.98), 0.5, 45.0);
    const double B = r_loc_cm_.bound;
    const double D = r_loc_deg_.bound;

    std::vector<LegendItem> items = {
        {"횡 (+좌)", cErrLat, 0, valueText(l_cr, tq, kHold, "%+.1f cm"), "−000.0 cm",
         l_cr.anyIn(t0, t1)},
        {"종 (+앞)", cErrAlong, 0, valueText(l_al, tq, kHold, "%+.1f cm"), "−000.0 cm",
         l_al.anyIn(t0, t1)},
        {"yaw (°, 오른쪽 축)", cErrYaw, 0, valueText(l_yaw, tq, kHold, "%+.2f°"), "−00.00°",
         l_yaw.anyIn(t0, t1)},
    };
    QString sub = QStringLiteral("cm · est − GT");
    if (loc_n_ > 0) {
      sub += QStringLiteral(" · 누적 xy rms %1 cm (n=%2)")
                 .arg(100.0 * std::sqrt(loc_sq_sum_ / loc_n_), 0, 'f', 1)
                 .arg(loc_n_);
    }
    const int lines = headerLines(QStringLiteral("위치추정 오차"), sub, items, 0.0);
    p3 = plotOf(c3, lines);
    drawChartFrame(p, c3, QStringLiteral("위치추정 오차"), sub, items, p3, 0.0, lines);
    drawTimeGrid(p3);
    drawGrid(p, p3, t0, -B, B, {-B, -0.5 * B, 0.0, 0.5 * B, B}, true, cTick, "", true);
    drawGrid(p, p3, t0, -D, D, {-D, 0.0, D}, false, cErrYaw, "°", false);
    drawSeries(p, l_yaw, p3, t0, t1, -D, D, QPen(cErrYaw, 1.6), kGapSlow, true);
    drawSeries(p, l_al, p3, t0, t1, -B, B, QPen(cErrAlong, 1.9), kGapSlow, true);
    drawSeries(p, l_cr, p3, t0, t1, -B, B, QPen(cErrLat, 2.1), kGapSlow, true);
    if (!l_cr.anyIn(t0, t1) && have_clock) {
      drawEmptyNote(p, p3, QStringLiteral("est·GT 짝 대기 중 — /localization/%1/odometry 와 "
                                          "/carla/%1/odometry").arg(ego_));
    }
  }

  // ── 시간축 ────────────────────────────────────────────────────────────────
  {
    const double y = c3.bottom() + 3.0;
    p.setFont(makeFont(12));
    p.setPen(cTick);
    for (double k = 0.0; k <= window_s_ + 1e-9; k += tstep) {
      const double x = timeToX(t1 - k, t0);
      const QString txt = k < 1e-9 ? (paused_ ? QStringLiteral("정지 시점")
                                              : QStringLiteral("지금"))
                                   : minusSign(QString::asprintf("-%.0f s", k));
      const double w = 60.0;
      const Qt::Alignment al = k < 1e-9 ? (Qt::AlignRight | Qt::AlignTop)
                                        : (Qt::AlignHCenter | Qt::AlignTop);
      const QRectF r = k < 1e-9 ? QRectF(x - w, y, w, 16) : QRectF(x - w / 2, y, w, 16);
      p.drawText(r, al, txt);
    }
  }

  // ── 마우스 커서 ──────────────────────────────────────────────────────────
  if (hovering) {
    p.setPen(QPen(QColor(255, 255, 255, 110), 1.0, Qt::DashLine));
    for (const QRectF& r : {p1, p2, p3}) {
      p.drawLine(QPointF(hover_x_, r.top()), QPointF(hover_x_, r.bottom()));
    }
    const QString txt = minusSign(QString::asprintf("%.1f s", tq - t1));
    const QFont f = makeFont(12, true);
    const double w = QFontMetricsF(f).horizontalAdvance(txt) + 12.0;
    const QRectF box(std::clamp(hover_x_ - w / 2, 0.0, W - w), c3.bottom() + 2.0, w, 17.0);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0x3a, 0x40, 0x4a));
    p.drawRoundedRect(box, 4, 4);
    p.setFont(f);
    p.setPen(Qt::white);
    p.drawText(box, Qt::AlignCenter, txt);
  }

  // ── 일시정지 표시 ────────────────────────────────────────────────────────
  if (paused_) {
    const QFont f = makeFont(12, true);
    const QString txt = QStringLiteral("일시정지 — 클릭하면 재개");
    const double w = QFontMetricsF(f).horizontalAdvance(txt) + 18.0;
    const QRectF box(p1.right() - w - 6.0, p1.top() + 6.0, w, 22.0);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0x2a, 0x22, 0x10, 235));
    p.drawRoundedRect(box, 5, 5);
    p.setPen(QPen(cPause, 1.2));
    p.setBrush(Qt::NoBrush);
    p.drawRoundedRect(box, 5, 5);
    p.setFont(f);
    p.setPen(cPause);
    p.drawText(box, Qt::AlignCenter, txt);
  }
}

// 다시 그리기는 패널 타이머(20 Hz)가 한다 — 마우스가 움직일 때마다 그리지 않는다.
void PlotCanvas::mouseMoveEvent(QMouseEvent* e) {
  hover_ = true;
  hover_x_ = e->pos().x();
}

void PlotCanvas::leaveEvent(QEvent*) { hover_ = false; }

void PlotCanvas::mousePressEvent(QMouseEvent* e) {
  if (e->button() != Qt::LeftButton) return;
  press_pos_ = e->pos();
  press_valid_ = true;
}

// 누른 곳에서 뗄 때만 일시정지 토글 (끌기·도크 이동은 무시).
void PlotCanvas::mouseReleaseEvent(QMouseEvent* e) {
  if (e->button() != Qt::LeftButton || !press_valid_) return;
  press_valid_ = false;
  if ((e->pos() - press_pos_).manhattanLength() > 4) return;
  togglePause();
}

void PlotCanvas::contextMenuEvent(QContextMenuEvent* e) {
  QMenu menu(this);
  QMenu* win = menu.addMenu(QStringLiteral("시간 창"));
  for (double s : {10.0, 20.0, 30.0, 60.0}) {
    QAction* a = win->addAction(QStringLiteral("%1 초").arg(s, 0, 'f', 0));
    a->setCheckable(true);
    a->setChecked(std::fabs(window_s_ - s) < 1e-6);
    connect(a, &QAction::triggered, this, [this, s]() {
      setWindowSec(s);
      Q_EMIT settingsChanged();
    });
  }
  menu.addSeparator();
  QAction* pause = menu.addAction(paused_ ? QStringLiteral("재개")
                                          : QStringLiteral("일시정지"));
  connect(pause, &QAction::triggered, this, [this]() { togglePause(); });
  QAction* clr = menu.addAction(QStringLiteral("기록 지우기"));
  connect(clr, &QAction::triggered, this, [this]() {
    clearAll();
    update();
  });
  menu.exec(e->globalPos());
}

// ── ControlPlotsPanel ───────────────────────────────────────────────────────

ControlPlotsPanel::ControlPlotsPanel(QWidget* parent) : rviz_common::Panel(parent) {
  canvas_ = new PlotCanvas(this);
  auto* lay = new QVBoxLayout;
  lay->setContentsMargins(0, 0, 0, 0);
  lay->addWidget(canvas_);
  setLayout(lay);
  connect(canvas_, &PlotCanvas::settingsChanged, this, [this]() { Q_EMIT configChanged(); });
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &ControlPlotsPanel::onTick);
}

ControlPlotsPanel::~ControlPlotsPanel() {
  if (timer_) timer_->stop();
  // 구독 스레드를 먼저 세운다 — 콜백이 canvas_ 와 버퍼를 쓴다.
  stop_.store(true);
  if (spin_thread_.joinable()) spin_thread_.join();
  wheel_sub_.reset();
  status_sub_.reset();
  vcmd_sub_.reset();
  cmd_sub_.reset();
  gt_sub_.reset();
  est_sub_.reset();
  if (executor_ && cb_group_) executor_->remove_callback_group(cb_group_);
}

void ControlPlotsPanel::onInitialize() {
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive,
                                           /*automatically_add_to_executor_with_node=*/false);
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_callback_group(cb_group_, node_->get_node_base_interface());
  subscribe();
  // spin() 대신 짧은 spin_once 반복: 소멸자가 stop_ 만 세우면 100 ms 안에 끝난다.
  spin_thread_ = std::thread([this]() {
    while (!stop_.load() && rclcpp::ok()) {
      executor_->spin_once(std::chrono::milliseconds(100));
    }
  });
  timer_->start(50);  // 20 Hz 다시 그림
}

double ControlPlotsPanel::nowSec() const {
  return node_ ? node_->now().seconds() : 0.0;
}

double ControlPlotsPanel::stampOr(const builtin_interfaces::msg::Time& st,
                                  double now) const {
  const double t = st.sec + st.nanosec * 1e-9;
  if (t <= 0.0 || std::fabs(t - now) > 2.0) return now;
  return t;
}

double ControlPlotsPanel::cmdStamp(const builtin_interfaces::msg::Time& st,
                                   double now) const {
  const double t = st.sec + st.nanosec * 1e-9;
  const double age = now - t;
  return (t > 0.0 && age >= -0.05 && age <= 0.15) ? t : now;
}

void ControlPlotsPanel::drainLoc() {
  std::lock_guard<std::mutex> lk(loc_mu_);
  while (!est_pending_.empty() && !gt_buf_.empty()) {
    const PoseSample est = est_pending_.front();
    if (est.t > gt_buf_.back().t) break;  // GT 가 따라올 때까지 기다림
    est_pending_.pop_front();
    if (est.t < gt_buf_.front().t) continue;  // GT 버퍼보다 오래됨
    auto it = std::lower_bound(
        gt_buf_.begin(), gt_buf_.end(), est.t,
        [](const PoseSample& g, double tt) { return g.t < tt; });
    const PoseSample& b = *it;
    const PoseSample& a = (it == gt_buf_.begin()) ? b : *std::prev(it);
    LocErr e;
    if (localizationError(a, b, est, 0.2, &e)) canvas_->pushLoc(est.t, e);
  }
}

void ControlPlotsPanel::subscribe() {
  if (!node_ || !cb_group_) return;
  using carla_msgs::msg::CarlaEgoVehicleControl;
  using carla_msgs::msg::CarlaEgoVehicleStatus;
  using carla_msgs::msg::CarlaWheelOdometry;
  using snu_taxi_control_msgs::msg::ControlCommand;
  using nav_msgs::msg::Odometry;

  // best effort 구독은 reliable / best effort 발행자 모두와 맞는다.
  const auto qos = rclcpp::SensorDataQoS();
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = cb_group_;
  const std::string carla = "/carla/" + ego_ + "/";

  wheel_sub_ = node_->create_subscription<CarlaWheelOdometry>(
      carla + "wheel_odometry", qos,
      [this](CarlaWheelOdometry::ConstSharedPtr m) {
        const double now = nowSec();
        if (now <= 0.0) return;
        const double t = stampOr(m->header.stamp, now);
        std::vector<double> w(m->wheel_steer.begin(), m->wheel_steer.end());
        double df = 0.0;
        double dr = 0.0;
        if (!axleSteerFromWheels(w, &df, &dr)) return;
        canvas_->push(kSteerFReal, t, kRad2Deg * df);
        canvas_->push(kSteerRReal, t, kRad2Deg * dr);
      },
      opts);

  status_sub_ = node_->create_subscription<CarlaEgoVehicleStatus>(
      carla + "vehicle_status", qos,
      [this](CarlaEgoVehicleStatus::ConstSharedPtr m) {
        const double now = nowSec();
        if (now <= 0.0) return;
        const double t = stampOr(m->header.stamp, now);
        canvas_->push(kVReal, t, std::fabs(m->velocity));
        canvas_->push(kThrottle, t, 100.0 * std::clamp<double>(m->control.throttle, 0.0, 1.0));
        canvas_->push(kBrake, t, 100.0 * std::clamp<double>(m->control.brake, 0.0, 1.0));
        canvas_->push(kHandBrake, t, m->control.hand_brake ? 1.0 : 0.0);
      },
      opts);

  // CARLA 로 나간 명령 (carla_control_adapter 출력). stamp 는 발행 시각(sim).
  vcmd_sub_ = node_->create_subscription<CarlaEgoVehicleControl>(
      carla + "vehicle_control_cmd", qos,
      [this](CarlaEgoVehicleControl::ConstSharedPtr m) {
        const double now = nowSec();
        if (now <= 0.0) return;
        const double t = cmdStamp(m->header.stamp, now);
        // CARLA steer (오른쪽 +) → 바퀴각 [deg, 좌+]
        double df = 0.0;
        double dr = 0.0;
        wheelSteerFromCommand(m->steer, m->rear_steer, df_max_deg_.load() / kRad2Deg,
                              dr_max_deg_.load() / kRad2Deg, &df, &dr);
        canvas_->push(kSteerFCarla, t, kRad2Deg * df);
        canvas_->push(kSteerRCarla, t, kRad2Deg * dr);
      },
      opts);

  // actuation 명령 (바퀴각 + 속도 기준)
  cmd_sub_ = node_->create_subscription<ControlCommand>(
      "/control/" + ego_ + "/command", qos,
      [this](ControlCommand::ConstSharedPtr m) {
        const double now = nowSec();
        if (now <= 0.0) return;
        const double t = cmdStamp(m->header.stamp, now);
        canvas_->push(kSteerFCmd, t, kRad2Deg * m->delta_f);
        canvas_->push(kSteerRCmd, t, kRad2Deg * m->delta_r);
        if (std::isfinite(m->v_target)) canvas_->push(kVTarget, t, m->v_target);
      },
      opts);

  gt_sub_ = node_->create_subscription<Odometry>(
      carla + "odometry", qos,
      [this](Odometry::ConstSharedPtr m) {
        const double now = nowSec();
        if (now <= 0.0) return;
        const double t = stampOr(m->header.stamp, now);
        const auto& q = m->pose.pose;
        {
          std::lock_guard<std::mutex> lk(loc_mu_);
          if (!gt_buf_.empty() && t < gt_buf_.back().t - 1.0) {  // 시계 역행
            gt_buf_.clear();
            est_pending_.clear();
          }
          if (gt_buf_.empty() || t > gt_buf_.back().t) {
            gt_buf_.push_back({t, q.position.x, q.position.y, q.position.z,
                               yawOf(q.orientation)});
          }
          while (!gt_buf_.empty() && gt_buf_.front().t < t - 2.0) gt_buf_.pop_front();
        }
        drainLoc();
      },
      opts);

  est_sub_ = node_->create_subscription<Odometry>(
      "/localization/" + ego_ + "/odometry", qos,
      [this](Odometry::ConstSharedPtr m) {
        const double now = nowSec();
        if (now <= 0.0) return;
        const double t = stampOr(m->header.stamp, now);
        canvas_->push(kVEst, t, std::hypot(m->twist.twist.linear.x, m->twist.twist.linear.y));
        const auto& q = m->pose.pose;
        {
          std::lock_guard<std::mutex> lk(loc_mu_);
          est_pending_.push_back({t, q.position.x, q.position.y, q.position.z,
                                  yawOf(q.orientation)});
          while (est_pending_.size() > 64) est_pending_.pop_front();  // GT 가 끊긴 경우
        }
        drainLoc();
      },
      opts);
}

void ControlPlotsPanel::onTick() {
  const double now = nowSec();
  if (now > 0.0) {
    if (last_now_ > 0.0 && now < last_now_ - 1.0) {  // 시뮬레이션 재시작 (시계 역행)
      canvas_->clearAll();
      std::lock_guard<std::mutex> lk(loc_mu_);
      gt_buf_.clear();
      est_pending_.clear();
    }
    last_now_ = now;
    canvas_->setNow(now);
  }
  if (isVisible()) canvas_->update();
}

void ControlPlotsPanel::save(rviz_common::Config config) const {
  rviz_common::Panel::save(config);
  config.mapSetValue("window_s", canvas_->windowSec());
  config.mapSetValue("ego_role_name", QString::fromStdString(ego_));
  config.mapSetValue("delta_f_max_deg", df_max_deg_.load());
  config.mapSetValue("delta_r_max_deg", dr_max_deg_.load());
}

void ControlPlotsPanel::load(const rviz_common::Config& config) {
  rviz_common::Panel::load(config);
  float f = 0.0f;
  if (config.mapGetFloat("window_s", &f) && f >= 5.0f && f <= 120.0f) {
    canvas_->setWindowSec(f);
  }
  QString s;
  if (config.mapGetFloat("delta_f_max_deg", &f) && f > 1.0f) df_max_deg_.store(f);
  if (config.mapGetFloat("delta_r_max_deg", &f) && f > 1.0f) dr_max_deg_.store(f);
  if (config.mapGetString("ego_role_name", &s) && !s.isEmpty() &&
      s.toStdString() != ego_) {
    ego_ = s.toStdString();
    canvas_->setEgo(s);
    subscribe();
  }
}

}  // namespace snu_taxi_rviz_panels

PLUGINLIB_EXPORT_CLASS(snu_taxi_rviz_panels::ControlPlotsPanel, rviz_common::Panel)
