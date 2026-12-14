#include "uav_sword/safety.hpp"

#include <algorithm>
#include <cmath>

#include "uav_sword/command.hpp"

namespace uav_sword {

namespace {
double clampd(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }
}  // namespace

Vec3 SafetyFilter::push_out_of_keepout(const Vec3& p, const Vec3& from, std::uint32_t& flags) const noexcept {
  const double r = cfg_.keepout_radius;
  if (!(r > 0.0)) return p;
  const double h = std::hypot(p.x, p.y);
  if (h >= r) return p;
  flags |= kCmdKeepoutPushed;
  // 원기둥 바깥 둘레로 밀어낸다. 한가운데면 직전 위치 쪽으로, 그것도 가운데면 정면(+X)으로.
  double ux = p.x, uy = p.y;
  if (h < 1e-9) {
    ux = from.x;
    uy = from.y;
    const double hf = std::hypot(ux, uy);
    if (hf < 1e-9) {
      ux = 1.0;
      uy = 0.0;
    } else {
      ux /= hf;
      uy /= hf;
    }
  } else {
    ux /= h;
    uy /= h;
  }
  return {ux * r, uy * r, p.z};
}

Vec3 SafetyFilter::confine(const Vec3& p, std::uint32_t& flags) const noexcept {
  Vec3 c{clampd(p.x, cfg_.fence_min.x, cfg_.fence_max.x), clampd(p.y, cfg_.fence_min.y, cfg_.fence_max.y),
         clampd(p.z, cfg_.fence_min.z, cfg_.fence_max.z)};
  if (c.x != p.x || c.y != p.y || c.z != p.z) flags |= kCmdFenceClamped;
  c = push_out_of_keepout(c, pos_, flags);
  return c;
}

Vec3 SafetyFilter::step(const Vec3& desired, double dt, std::uint32_t& flags) noexcept {
  if (!finite(desired)) {
    flags |= kCmdRejectedNonFinite;
    return pos_;
  }
  dt = clampd(dt, 0.0, 0.1);
  const Vec3 goal = confine(desired, flags);
  Vec3 delta = goal - pos_;
  // 위아래 속도 먼저, 그다음 3차원 속도
  const double max_dz = cfg_.vz_max * dt;
  if (std::fabs(delta.z) > max_dz) {
    delta.z = delta.z > 0 ? max_dz : -max_dz;
    flags |= kCmdSpeedLimited;
  }
  const double max_step = cfg_.v_max * dt;
  const double len = norm(delta);
  if (len > max_step) {
    delta = delta * (max_step / len);
    flags |= kCmdSpeedLimited;
  }
  Vec3 next = pos_ + delta;
  // 직선으로 가면 사용자 몸 둘레(원기둥)로 들어갈 때: 원기둥 둘레를 따라 목표 쪽으로 돈다.
  // (그냥 밖으로 밀어내기만 하면 정면 -> 등 뒤처럼 정반대로 갈 때 앞에서 멈춰 버린다)
  const double r = cfg_.keepout_radius;
  const double hc = std::hypot(pos_.x, pos_.y);
  if (r > 0.0 && std::hypot(next.x, next.y) < r && hc >= r - 1e-9) {
    flags |= kCmdKeepoutPushed;
    const double ac = std::atan2(pos_.y, pos_.x);
    double da = std::atan2(goal.y, goal.x) - ac;
    while (da > kPi) da -= 2.0 * kPi;
    while (da < -kPi) da += 2.0 * kPi;
    const double max_da = max_step / r;
    if (da > max_da) da = max_da;
    if (da < -max_da) da = -max_da;
    const double a = ac + da;
    next = Vec3{r * std::cos(a), r * std::sin(a), next.z};
  }
  // 그래도 안쪽이면 (처음부터 안에 있었던 경우 등) 밖으로 밀어낸다
  next = push_out_of_keepout(next, pos_, flags);
  // 원기둥 둘레로 밀려 움직인 거리가 한 걸음보다 길어지지 않게 다시 자른다
  const Vec3 moved = next - pos_;
  const double ml = norm(moved);
  if (ml > max_step && ml > 0.0) {
    next = pos_ + moved * (max_step / ml);
    next = push_out_of_keepout(next, pos_, flags);
  }
  pos_ = next;
  return pos_;
}

Vec3 SafetyFilter::step_land(double dt) noexcept {
  dt = clampd(dt, 0.0, 0.1);
  pos_.z = std::max(0.0, pos_.z - cfg_.land_speed * dt);
  return pos_;
}

}  // namespace uav_sword
