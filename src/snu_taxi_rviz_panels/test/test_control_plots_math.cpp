// ControlPlots 패널의 계산 함수 시험 (Qt 위젯 없이).
#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "control_plots_panel.hpp"

using snu_taxi_rviz_panels::LocErr;
using snu_taxi_rviz_panels::PoseSample;
using snu_taxi_rviz_panels::Series;

TEST(AxleSteer, AxleEquivalentAngle) {
  double df = 0.0;
  double dr = 0.0;
  // 좌우 같은 각 → 그대로
  ASSERT_TRUE(snu_taxi_rviz_panels::axleSteerFromWheels({0.2, 0.2, -0.1, -0.1}, &df, &dr));
  EXPECT_NEAR(df, 0.2, 1e-12);
  EXPECT_NEAR(dr, -0.1, 1e-12);
  // 애커만 (안쪽 바퀴가 더 큼) → atan(½(tan a + tan b))
  ASSERT_TRUE(snu_taxi_rviz_panels::axleSteerFromWheels({0.30, 0.25, 0.0, 0.0}, &df, &dr));
  EXPECT_NEAR(df, std::atan(0.5 * (std::tan(0.30) + std::tan(0.25))), 1e-12);
  EXPECT_FALSE(snu_taxi_rviz_panels::axleSteerFromWheels({0.1, 0.1, 0.1}, &df, &dr));
  EXPECT_FALSE(snu_taxi_rviz_panels::axleSteerFromWheels({0.1, 0.1, 0.1, 0.1, 0.1, 0.1}, &df, &dr));
  EXPECT_FALSE(snu_taxi_rviz_panels::axleSteerFromWheels({NAN, 0.1, 0.1, 0.1}, &df, &dr));
  EXPECT_FALSE(snu_taxi_rviz_panels::axleSteerFromWheels({1.6, 0.1, 0.1, 0.1}, &df, &dr));
}

TEST(SeriesTest, HoldAndOrdering) {
  Series s;
  s.push(1.0, 10.0);
  s.push(2.0, 20.0);
  s.push(1.5, 99.0);  // 역행 → 버림
  s.push(2.0, 21.0);  // 같은 시각 → 갱신
  ASSERT_EQ(s.samples().size(), 2u);
  double v = 0.0;
  EXPECT_TRUE(s.at(2.5, 1.0, &v));
  EXPECT_DOUBLE_EQ(v, 21.0);
  EXPECT_FALSE(s.at(3.5, 1.0, &v));  // 너무 오래됨
  EXPECT_FALSE(s.at(0.5, 1.0, &v));  // 첫 표본 전
  EXPECT_TRUE(s.anyIn(1.9, 2.1));
  EXPECT_FALSE(s.anyIn(2.1, 3.0));
  s.trimBefore(1.5);
  EXPECT_EQ(s.samples().size(), 1u);
}

TEST(LocalizationError, InterpolatesGtAndSplitsAlongGtHeading) {
  // GT 가 북쪽(yaw = pi/2)으로 0.05 s 에 0.1 m 진행. est 는 그 사이 시각, GT 보다 앞 0.2 m · 왼쪽 0.03 m.
  const PoseSample a{10.00, 5.0, 1.00, 0.0, M_PI / 2};
  const PoseSample b{10.05, 5.0, 1.10, 0.0, M_PI / 2};
  const PoseSample est{10.025, 5.0 - 0.03, 1.05 + 0.20, 0.0, M_PI / 2 + 0.01};
  LocErr e;
  ASSERT_TRUE(snu_taxi_rviz_panels::localizationError(a, b, est, 0.2, &e));
  EXPECT_NEAR(e.along_m, 0.20, 1e-9);   // 북쪽 = 앞
  EXPECT_NEAR(e.cross_m, 0.03, 1e-9);   // 서쪽 = 왼쪽 +
  EXPECT_NEAR(e.yaw_rad, 0.01, 1e-12);
}

TEST(LocalizationError, RejectsWideGtGapAndWrapsYaw) {
  const PoseSample a{0.0, 0, 0, 0, M_PI - 0.01};
  const PoseSample b{0.5, 0, 0, 0, M_PI - 0.01};
  LocErr e;
  EXPECT_FALSE(snu_taxi_rviz_panels::localizationError(a, b, {0.2, 0, 0, 0, 0}, 0.2, &e));
  const PoseSample c{0.1, 0, 0, 0, -M_PI + 0.01};  // ±pi 경계
  ASSERT_TRUE(snu_taxi_rviz_panels::localizationError(a, c, {0.05, 0, 0, 0, -M_PI + 0.02}, 0.2, &e));
  EXPECT_NEAR(e.yaw_rad, 0.02, 1e-9);  // GT 보간 yaw = pi(≡-pi), est = -pi+0.02
}

TEST(WheelSteer, CommandInvertsTheAdapterMapping) {
  // 어댑터: steer = -delta_f / delta_f_max → 역환산 -steer * delta_max
  double df = 0.0;
  double dr = 0.0;
  snu_taxi_rviz_panels::wheelSteerFromCommand(-0.5, 0.25, 0.6, 0.4, &df, &dr);
  EXPECT_NEAR(df, 0.3, 1e-12);
  EXPECT_NEAR(dr, -0.1, 1e-12);
}
