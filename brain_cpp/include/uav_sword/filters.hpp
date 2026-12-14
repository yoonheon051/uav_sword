// 자세 추정(상보 필터)과 손떨림 거르기(One-Euro). 힙을 쓰지 않는다.
#pragma once

#include "uav_sword/vec.hpp"

namespace uav_sword {

// ---------------------------------------------------------------- 자세: 상보 필터
//
// 워치의 자세 값(Game Rotation Vector)은 기기 안에서 자이로·가속도를 섞은 것인데, 빠르게 내지를 때
// 손의 가속을 '기울어짐'으로 착각한다 (docs/devlog.md 5장). 그래서
//   예측: 직전 자세를 자이로로 dt 만큼 돌린다          q_pred = q ⊗ exp(ω dt / 2)   (빠르고 매끈함, 대신 흐름)
//   보정: 워치 자세 쪽으로 조금씩 끌어당긴다           q = nlerp(q_pred, q_watch, dt / (tau + dt))
// 짧은 시간(< tau)에는 자이로를, 긴 시간에는 워치 자세를 믿는다.
//
// mode = Watch 이면 워치 자세를 그대로 쓴다 (1단계 Python 판과 같음, 기본값).
enum class AttitudeMode { Watch, Fused };

struct AttitudeConfig {
  AttitudeMode mode = AttitudeMode::Watch;
  double tau = 0.3;  // s. 클수록 자이로를 오래 믿는다
};

class AttitudeFilter {
 public:
  explicit AttitudeFilter(const AttitudeConfig& cfg = AttitudeConfig{}) noexcept : cfg_(cfg) {}
  void reset() noexcept { init_ = false; }
  // q_watch 가 비어 있으면(norm² < 0.5) 그대로 돌려준다 (판정 코드가 '자세 없음'으로 본다).
  Quat update(const Quat& q_watch, const Vec3& gyro_body, double dt) noexcept;
  const Quat& state() const noexcept { return q_; }

 private:
  AttitudeConfig cfg_;
  bool init_ = false;
  Quat q_;
};

// ---------------------------------------------------------------- 손떨림: One-Euro 필터
//
// Casiez 등, "1€ Filter" (CHI 2012). 느리게 움직일 때는 차단 주파수를 낮춰 떨림을 없애고,
// 빠르게 움직일 때는 높여서 지연을 줄인다:  fc = min_cutoff + beta·|속도|
struct OneEuroConfig {
  double min_cutoff = 1.5;  // Hz, 가만히 있을 때
  double beta = 1.5;        // 속도(m/s)에 따라 차단 주파수를 올리는 정도
  double d_cutoff = 1.0;    // Hz, 속도 추정용
};

class OneEuro1D {
 public:
  double filter(double x, double dt, const OneEuroConfig& c) noexcept;
  void reset() noexcept { init_ = false; }

 private:
  bool init_ = false;
  double x_ = 0.0;
  double dx_ = 0.0;
};

class OneEuro3D {
 public:
  explicit OneEuro3D(const OneEuroConfig& cfg = OneEuroConfig{}) noexcept : cfg_(cfg) {}
  Vec3 filter(const Vec3& v, double dt) noexcept {
    return {x_.filter(v.x, dt, cfg_), y_.filter(v.y, dt, cfg_), z_.filter(v.z, dt, cfg_)};
  }
  void reset() noexcept {
    x_.reset();
    y_.reset();
    z_.reset();
  }

 private:
  OneEuroConfig cfg_;
  OneEuro1D x_, y_, z_;
};

}  // namespace uav_sword
