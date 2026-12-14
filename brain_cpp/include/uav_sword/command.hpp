// 드론에 보낼 명령과 명령 출력 인터페이스.
// 두뇌(Brain)는 이 인터페이스만 안다. 실제 드론(Crazyflie), 모의 드론, CSV 기록은 모두 CommandSink 다.
#pragma once

#include <cmath>
#include <cstdint>

#include "uav_sword/vec.hpp"

namespace uav_sword {

enum class FlightMode : std::uint8_t {
  Idle,   // 아직 무장 전 (정면 보정 전 / 정지 후). 드론에 아무것도 보내지 않는다
  Track,  // 손을 따라감
  Hold,   // 입력이 잠깐 끊김 -> 제자리
  Land,   // 입력이 오래 끊김 -> 제자리에서 천천히 내려옴
  Stop,   // 땅에 닿음 -> 모터 정지 (정면 보정을 다시 해야 풀림)
};

const char* to_string(FlightMode m) noexcept;

enum CommandFlags : std::uint32_t {
  kCmdFenceClamped = 1u << 0,    // 울타리 밖을 가리켜 잘림
  kCmdKeepoutPushed = 1u << 1,   // 사용자 몸 가까이라 밀려남
  kCmdSpeedLimited = 1u << 2,    // 최대 속도로 잘림
  kCmdRejectedNonFinite = 1u << 3,  // 계산 값이 숫자가 아니어서 버림 (제자리)
};

// 사용자 좌표계: +X = 사용자 정면, +Y = 왼쪽, +Z = 위, 원점 = 사용자 발밑, 단위 m.
struct Command {
  FlightMode mode = FlightMode::Idle;
  double t = 0.0;        // 만든 시각 (s, 단조 시계)
  Vec3 pos;              // 위치 명령 (안전 처리 후)
  double yaw_deg = 0.0;  // 검끝 방향
  Vec3 desired;          // 안전 처리 전 (기록용)
  bool drawn = false;
  bool thrusting = false;
  std::uint32_t events = 0;  // EventBits
  std::uint32_t flags = 0;   // CommandFlags
};

class CommandSink {
 public:
  virtual ~CommandSink() = default;
  // 실시간 루프에서 불린다. 메모리를 새로 잡거나 오래 막히지 않아야 한다.
  virtual void send(const Command& cmd) noexcept = 0;
  virtual const char* name() const noexcept = 0;
};

// 사용자 좌표 -> 비행장(드론 위치 추적계, 예: Lighthouse) 좌표.
// 사용자가 서 있는 곳(origin)과 사용자가 바라보는 방향(yaw)을 비행장 좌표로 준다.
struct ArenaFrame {
  Vec3 origin;
  double yaw_deg = 0.0;
};

inline Vec3 to_arena(const Vec3& p, const ArenaFrame& f) noexcept {
  return rotate_z(p, f.yaw_deg / kRadToDeg) + f.origin;
}
inline double yaw_to_arena(double yaw_deg, const ArenaFrame& f) noexcept {
  double y = yaw_deg + f.yaw_deg;
  while (y > 180.0) y -= 360.0;
  while (y <= -180.0) y += 360.0;
  return y;
}

}  // namespace uav_sword
