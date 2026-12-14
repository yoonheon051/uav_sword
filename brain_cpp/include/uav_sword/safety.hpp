// 안전 울타리: 위치 명령을 상자 안으로 자르고, 사용자 몸 둘레 원기둥에서 밀어내고, 속도를 제한한다.
#pragma once

#include <cstdint>

#include "uav_sword/vec.hpp"

namespace uav_sword {

struct SafetyConfig {
  // 울타리 (사용자 좌표, m). 기본값은 3 m 찌르기 + 머리 위 여유를 담는 실내 그물망 크기.
  Vec3 fence_min{-3.0, -3.0, 0.3};
  Vec3 fence_max{3.5, 3.0, 2.5};
  // 사용자 몸 둘레 금지 원기둥 (x, y 원점 중심, 높이 제한 없음). 회수 위치(0.3, -0.5)는 0.58 m 라 바깥.
  double keepout_radius = 0.5;
  double v_max = 2.0;   // m/s, 위치 명령이 움직일 수 있는 최대 속도 (3차원)
  double vz_max = 1.0;  // m/s, 위아래 최대 속도
  // 입력이 끊겼을 때
  double hold_after = 0.25;  // s 동안 패킷이 없으면 제자리
  double land_after = 2.0;   // s 동안 없으면 착륙
  double land_speed = 0.4;   // m/s, 착륙 하강 속도
  double land_z = 0.08;      // m, 이 높이 아래면 모터 정지
  // 드론이 처음 놓인 곳 (사용자 좌표). 무장하면 여기서부터 속도 제한을 지키며 떠오른다.
  Vec3 start_pos{0.3, -0.5, 0.0};
};

class SafetyFilter {
 public:
  explicit SafetyFilter(const SafetyConfig& cfg = SafetyConfig{}) noexcept : cfg_(cfg), pos_(cfg.start_pos) {}

  void reset(const Vec3& pos) noexcept { pos_ = pos; }
  const Vec3& position() const noexcept { return pos_; }
  const SafetyConfig& config() const noexcept { return cfg_; }

  // 원하는 위치 -> 안전한 다음 위치 (dt 초 뒤). flags 에 CommandFlags 를 더한다.
  Vec3 step(const Vec3& desired, double dt, std::uint32_t& flags) noexcept;
  // 착륙: 수평은 그대로, 아래로만 land_speed 로 (울타리 바닥 높이 무시)
  Vec3 step_land(double dt) noexcept;

  // 울타리·금지 원기둥만 (속도 제한 없음)
  Vec3 confine(const Vec3& p, std::uint32_t& flags) const noexcept;

 private:
  Vec3 push_out_of_keepout(const Vec3& p, const Vec3& from, std::uint32_t& flags) const noexcept;

  SafetyConfig cfg_;
  Vec3 pos_;
};

}  // namespace uav_sword
