// 작은 3차원 벡터·쿼터니언. 힙을 쓰지 않는다.
// 계산 순서는 pc/receiver.py 와 같게 맞춰 두었다 (같은 입력 -> 같은 비트에 가까운 결과).
#pragma once

#include <cmath>

namespace uav_sword {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;  // Python math.degrees 와 같은 상수

struct Vec3 {
  double x = 0.0, y = 0.0, z = 0.0;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }

// Python: sum(x * y for ...) -> 0 + a0*b0 + a1*b1 + a2*b2 (왼쪽부터 더함)
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double norm(const Vec3& a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
// Python lerp: x + (y - x) * t
inline Vec3 lerp(const Vec3& a, const Vec3& b, double t) {
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
}
inline bool finite(const Vec3& a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

// 세계 Z 축 둘레로 회전
inline Vec3 rotate_z(const Vec3& v, double angle) {
  const double c = std::cos(angle), s = std::sin(angle);
  return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
}

// (w, x, y, z). 워치 좌표 -> 세계 좌표 회전.
struct Quat {
  double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};

inline double norm2(const Quat& q) { return q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z; }
inline double dot(const Quat& a, const Quat& b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }
inline Quat conj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }
inline Quat neg(const Quat& q) { return {-q.w, -q.x, -q.y, -q.z}; }
inline Quat normalized(const Quat& q) {
  const double n = std::sqrt(norm2(q));
  if (!(n > 0.0)) return Quat{};
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}
// 해밀턴 곱 a ⊗ b
inline Quat mul(const Quat& a, const Quat& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
          a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

// receiver.py quat_rotate 와 같은 식: v' = v + w t + q.xyz × t,  t = 2 q.xyz × v
inline Vec3 rotate(const Quat& q, const Vec3& v) {
  const double tx = 2 * (q.y * v.z - q.z * v.y);
  const double ty = 2 * (q.z * v.x - q.x * v.z);
  const double tz = 2 * (q.x * v.y - q.y * v.x);
  return {v.x + q.w * tx + (q.y * tz - q.z * ty),
          v.y + q.w * ty + (q.z * tx - q.x * tz),
          v.z + q.w * tz + (q.x * ty - q.y * tx)};
}

// 몸 좌표 각속도 w (rad/s) 로 dt 초 돈 회전 (회전 벡터 -> 쿼터니언)
inline Quat from_rotation_vector(const Vec3& r) {
  const double angle = norm(r);
  if (angle < 1e-12) return normalized(Quat{1.0, 0.5 * r.x, 0.5 * r.y, 0.5 * r.z});
  const double s = std::sin(0.5 * angle) / angle;
  return {std::cos(0.5 * angle), r.x * s, r.y * s, r.z * s};
}

// 두 회전 사이 각도 (rad)
inline double angle_between(const Quat& a, const Quat& b) {
  double d = std::fabs(dot(normalized(a), normalized(b)));
  if (d > 1.0) d = 1.0;
  return 2.0 * std::acos(d);
}

}  // namespace uav_sword
