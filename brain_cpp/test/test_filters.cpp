#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "uav_sword/filters.hpp"

using namespace uav_sword;

namespace {
// 몸 좌표 각속도 w 로 dt 동안 돈 실제 자세 열 (sender_sim.py 와 같은 규약: q_dot = ½ q ⊗ (0, w))
Quat integrate(const Quat& q, const Vec3& w, double dt) { return normalized(mul(q, from_rotation_vector(w * dt))); }

Quat small_noise(std::mt19937& rng, double sigma_rad) {
  std::normal_distribution<double> n(0.0, sigma_rad);
  return from_rotation_vector({n(rng), n(rng), n(rng)});
}
}  // namespace

TEST(Attitude, WatchModeIsPassThrough) {
  AttitudeFilter f;  // 기본 Watch
  const Quat q{0.5, 0.5, -0.5, 0.5};
  const Quat out = f.update(q, {3, 2, 1}, 0.01);
  EXPECT_EQ(out.w, q.w);
  EXPECT_EQ(out.x, q.x);
  EXPECT_EQ(out.y, q.y);
  EXPECT_EQ(out.z, q.z);
}

TEST(Attitude, FusedFollowsPerfectData) {
  AttitudeFilter f({AttitudeMode::Fused, 0.3});
  Quat truth = from_rotation_vector({0.3, -0.2, 1.0});
  const Vec3 w{0.4, -1.1, 2.0};
  double worst = 0.0;
  for (int k = 0; k < 500; ++k) {
    truth = integrate(truth, w, 0.01);
    const Quat est = f.update(truth, w, 0.01);
    if (k > 0) worst = std::max(worst, angle_between(est, truth));
  }
  EXPECT_LT(worst, 1e-6);
}

TEST(Attitude, FusedHandlesSignFlip) {
  // q 와 -q 는 같은 자세. 워치가 부호를 바꿔 보내도 튀지 않아야 한다
  AttitudeFilter f({AttitudeMode::Fused, 0.3});
  const Quat q = from_rotation_vector({0.1, 0.2, 0.3});
  f.update(q, {0, 0, 0}, 0.01);
  const Quat out = f.update(neg(q), {0, 0, 0}, 0.01);
  EXPECT_LT(angle_between(out, q), 1e-9);
}

TEST(Attitude, FusedSmoothsNoisyWatchAttitude) {
  // 워치 자세에 1° 떨림이 있어도 자이로를 섞으면 덜 떨린다
  std::mt19937 rng(7);
  AttitudeFilter f({AttitudeMode::Fused, 0.3});
  Quat truth{};
  const Vec3 w{0.0, 0.5, 1.2};
  double raw_err = 0.0, fused_err = 0.0;
  int n = 0;
  for (int k = 0; k < 2000; ++k) {
    truth = integrate(truth, w, 0.01);
    const Quat meas = mul(truth, small_noise(rng, 1.0 / kRadToDeg));
    const Quat est = f.update(meas, w, 0.01);
    if (k > 200) {
      raw_err += angle_between(meas, truth);
      fused_err += angle_between(est, truth);
      ++n;
    }
  }
  EXPECT_LT(fused_err / n, 0.4 * raw_err / n);
}

TEST(Attitude, FusedIgnoresBriefWatchGlitch) {
  // 빠르게 내지를 때 워치 자세가 잠깐(0.1 s) 20° 튀는 경우 (docs/devlog.md 5장)
  AttitudeFilter f({AttitudeMode::Fused, 0.3});
  Quat truth{};
  double worst = 0.0;
  for (int k = 0; k < 300; ++k) {
    Quat meas = truth;
    if (k >= 100 && k < 110) meas = mul(truth, from_rotation_vector({0.0, 20.0 / kRadToDeg, 0.0}));
    const Quat est = f.update(meas, {0, 0, 0}, 0.01);
    if (k >= 100) worst = std::max(worst, angle_between(est, truth));
  }
  EXPECT_LT(worst * kRadToDeg, 7.0);  // 워치 그대로면 20°
}

TEST(Attitude, FusedPassesThroughMissingAttitude) {
  AttitudeFilter f({AttitudeMode::Fused, 0.3});
  const Quat zero{0, 0, 0, 0};
  const Quat out = f.update(zero, {1, 1, 1}, 0.01);
  EXPECT_LT(norm2(out), 0.5);  // '자세 없음'이 그대로 전달된다
}

TEST(OneEuro, ReducesJitterAtRest) {
  std::mt19937 rng(3);
  std::normal_distribution<double> n(0.0, 0.02);  // 손떨림 2 cm
  OneEuro3D f;
  double raw = 0.0, out = 0.0;
  for (int k = 0; k < 1000; ++k) {
    const Vec3 x{1.0 + n(rng), n(rng), 1.4 + n(rng)};
    const Vec3 y = f.filter(x, 0.01);
    if (k > 100) {
      raw += norm(x - Vec3{1.0, 0.0, 1.4});
      out += norm(y - Vec3{1.0, 0.0, 1.4});
    }
  }
  EXPECT_LT(out, 0.3 * raw);
}

TEST(OneEuro, FollowsFastMoveQuickly) {
  // 발검처럼 목표가 1.5 m 를 한 번에 건너뛸 때, 0.2 s 안에 90% 따라간다
  OneEuro3D f;
  for (int k = 0; k < 50; ++k) f.filter({0, 0, 0}, 0.01);
  int steps = 0;
  Vec3 y;
  while (steps < 100) {
    y = f.filter({1.5, 0, 0}, 0.01);
    ++steps;
    if (y.x >= 1.35) break;
  }
  EXPECT_LE(steps, 20);
}

TEST(OneEuro, LessLagThanPlainLowPassWhenMoving) {
  // 같은 정지 떨림 거르기 정도의 1차 저역 통과(1.5 Hz)보다 움직일 때 지연이 작다
  OneEuro1D f;
  const OneEuroConfig c;
  const double a = 1.0 / (1.0 + 1.0 / (2.0 * kPi * c.min_cutoff * 0.01));
  double lp = 0.0, x = 0.0, y = 0.0;
  for (int k = 0; k < 200; ++k) {
    x = 1.0 * k * 0.01;  // 1 m/s
    y = f.filter(x, 0.01, c);
    lp += a * (x - lp);
  }
  EXPECT_LT(x - y, 0.5 * (x - lp));
}

TEST(OneEuro, ZeroDtKeepsValue) {
  OneEuro1D f;
  const OneEuroConfig c;
  EXPECT_DOUBLE_EQ(f.filter(1.0, 0.01, c), 1.0);
  EXPECT_DOUBLE_EQ(f.filter(5.0, 0.0, c), 1.0);
}
