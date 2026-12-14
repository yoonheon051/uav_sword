#include "uav_sword/filters.hpp"

#include <cmath>

namespace uav_sword {

Quat AttitudeFilter::update(const Quat& q_watch, const Vec3& gyro_body, double dt) noexcept {
  if (cfg_.mode == AttitudeMode::Watch) return q_watch;
  if (norm2(q_watch) < 0.5) return q_watch;
  const Quat meas = normalized(q_watch);
  if (!init_ || !finite(gyro_body) || !(dt > 0.0)) {
    q_ = meas;
    init_ = true;
    return q_;
  }
  // 예측: 몸 좌표 각속도로 dt 만큼 회전 (q_dot = ½ q ⊗ (0, ω))
  const Quat pred = normalized(mul(q_, from_rotation_vector(gyro_body * dt)));
  // 같은 회전의 두 표현(q, -q) 중 가까운 쪽으로
  const Quat m = dot(pred, meas) < 0.0 ? neg(meas) : meas;
  const double k = dt / (cfg_.tau + dt);
  q_ = normalized(Quat{pred.w + (m.w - pred.w) * k, pred.x + (m.x - pred.x) * k,
                       pred.y + (m.y - pred.y) * k, pred.z + (m.z - pred.z) * k});
  return q_;
}

namespace {
double smoothing_factor(double dt, double cutoff) {
  const double tau = 1.0 / (2.0 * kPi * cutoff);
  return 1.0 / (1.0 + tau / dt);
}
}  // namespace

double OneEuro1D::filter(double x, double dt, const OneEuroConfig& c) noexcept {
  if (!init_ || !(dt > 0.0)) {
    if (!init_) {
      x_ = x;
      dx_ = 0.0;
      init_ = true;
    }
    return x_;
  }
  const double dx = (x - x_) / dt;
  const double a_d = smoothing_factor(dt, c.d_cutoff);
  dx_ = dx_ + a_d * (dx - dx_);
  const double cutoff = c.min_cutoff + c.beta * std::fabs(dx_);
  const double a = smoothing_factor(dt, cutoff);
  x_ = x_ + a * (x - x_);
  return x_;
}

}  // namespace uav_sword
