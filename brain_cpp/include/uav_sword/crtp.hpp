// Crazyflie CRTP 명령 패킷 만들기 (전송 없이 바이트만). crazyflie-lib-python commander.py 와 같은 배치.
//   포트 7 (generic setpoint), 채널 0:  [type:u8][payload...]
//     type 7 = position  : float x, y, z (m), yaw (deg)     — 비행 컨트롤러가 위치를 직접 따라간다 (위치 추적계 필요)
//     type 0 = stop      : 모터 정지
//   포트 7, 채널 1 (meta): [0:u8][remain_valid_ms:u32]       — notify setpoint stop (상위 명령기로 넘김)
// 모든 수는 리틀 엔디언.
#pragma once

#include <cstdint>
#include <cstring>

namespace uav_sword::crtp {

constexpr std::uint8_t kPortSetpointGeneric = 0x07;
constexpr std::uint8_t kChannelGeneric = 0;
constexpr std::uint8_t kChannelMeta = 1;
constexpr std::uint8_t kTypeStop = 0;
constexpr std::uint8_t kTypePosition = 7;
constexpr std::uint8_t kMetaNotifySetpointStop = 0;

struct Frame {
  std::uint8_t port = 0;
  std::uint8_t channel = 0;
  std::uint8_t size = 0;  // payload 길이 (최대 30)
  std::uint8_t payload[30] = {};
};

// CRTP 머리 바이트 (cflib: port<<4 | 3<<2 | channel)
inline std::uint8_t header(std::uint8_t port, std::uint8_t channel) {
  return static_cast<std::uint8_t>(((port & 0x0f) << 4) | (3 << 2) | (channel & 0x03));
}

namespace detail {
inline void put_f32(std::uint8_t* p, float v) {
  std::uint32_t u;
  std::memcpy(&u, &v, 4);
  p[0] = static_cast<std::uint8_t>(u);
  p[1] = static_cast<std::uint8_t>(u >> 8);
  p[2] = static_cast<std::uint8_t>(u >> 16);
  p[3] = static_cast<std::uint8_t>(u >> 24);
}
inline void put_u32(std::uint8_t* p, std::uint32_t u) {
  p[0] = static_cast<std::uint8_t>(u);
  p[1] = static_cast<std::uint8_t>(u >> 8);
  p[2] = static_cast<std::uint8_t>(u >> 16);
  p[3] = static_cast<std::uint8_t>(u >> 24);
}
}  // namespace detail

inline Frame position_setpoint(float x, float y, float z, float yaw_deg) {
  Frame f;
  f.port = kPortSetpointGeneric;
  f.channel = kChannelGeneric;
  f.size = 17;
  f.payload[0] = kTypePosition;
  detail::put_f32(f.payload + 1, x);
  detail::put_f32(f.payload + 5, y);
  detail::put_f32(f.payload + 9, z);
  detail::put_f32(f.payload + 13, yaw_deg);
  return f;
}

inline Frame stop_setpoint() {
  Frame f;
  f.port = kPortSetpointGeneric;
  f.channel = kChannelGeneric;
  f.size = 1;
  f.payload[0] = kTypeStop;
  return f;
}

inline Frame notify_setpoint_stop(std::uint32_t remain_valid_ms) {
  Frame f;
  f.port = kPortSetpointGeneric;
  f.channel = kChannelMeta;
  f.size = 5;
  f.payload[0] = kMetaNotifySetpointStop;
  detail::put_u32(f.payload + 1, remain_valid_ms);
  return f;
}

}  // namespace uav_sword::crtp
