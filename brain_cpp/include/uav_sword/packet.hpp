// 워치 UDP 패킷 (IGEO1 14칸 / IGEO2 17칸 CSV) 해석. 힙을 쓰지 않는다.
#pragma once

#include <cstddef>
#include <cstdint>

#include "uav_sword/vec.hpp"

namespace uav_sword {

struct WatchPacket {
  std::int64_t seq = 0;
  std::int64_t t_ms = 0;  // 워치 센서 시각
  Quat q{0.0, 0.0, 0.0, 0.0};  // 워치 -> 세계 (Game Rotation Vector, 지자기 없음)
  Vec3 gyro;  // rad/s, 워치 좌표
  Vec3 lin;   // m/s^2, 기기가 걸러 준 선형가속도
  bool drawn = false;  // 워치 발검 버튼 값
  bool has_raw = false;  // IGEO2 만 true
  Vec3 raw;   // m/s^2, 원본 가속도계 (중력 포함)
};

// text[0..len) 를 해석한다. 성공하면 true.
// receiver.py parse_packet 과 같은 규칙에 한 가지를 더한다: 숫자가 아닌 값(nan, inf)은 받지 않는다.
// (Python 판은 float("nan") 을 받아 상태를 망가뜨릴 수 있다. 드론에 그대로 가면 위험하다.)
bool parse_packet(const char* text, std::size_t len, WatchPacket& out) noexcept;

}  // namespace uav_sword
