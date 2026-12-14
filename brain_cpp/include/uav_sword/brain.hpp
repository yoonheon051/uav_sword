// 두뇌: 워치 패킷 하나 -> 드론 위치 명령 하나.
//
//   패킷 ─▶ 자세(AttitudeFilter) ─▶ 조준·손동작(SwordLogic, 1단계와 같음) ─▶ 손떨림 거르기(One-Euro 또는 1단계 lerp)
//        ─▶ 안전(SafetyFilter: 울타리·몸 둘레·최대 속도) ─▶ Command
//
//   on_tick(): 패킷이 끊겼는지 본다 (제자리 -> 착륙 -> 정지). 앱이 주기적으로(예: 100 Hz) 부른다.
//
// 모든 상태는 객체 안에 고정 크기로 있다. 처음 만든 뒤에는 on_packet / on_tick 이 메모리를 새로 잡지 않는다
// (test_realtime.cpp 가 operator new 를 세어 확인한다).
#pragma once

#include "uav_sword/command.hpp"
#include "uav_sword/filters.hpp"
#include "uav_sword/packet.hpp"
#include "uav_sword/safety.hpp"
#include "uav_sword/sword_logic.hpp"

namespace uav_sword {

enum class Smoothing {
  Lerp,     // 1단계와 같은 '패킷마다 25% 따라가기' (패킷 간격이 바뀌면 부드러움도 바뀐다)
  OneEuro,  // 시간 간격을 보는 One-Euro (기본)
};

struct BrainConfig {
  LogicConfig logic;
  AttitudeConfig attitude;
  Smoothing smoothing = Smoothing::OneEuro;
  OneEuroConfig one_euro;
  SafetyConfig safety;
};

class Brain {
 public:
  explicit Brain(const BrainConfig& cfg = BrainConfig{}) noexcept;

  // 워치 패킷 하나를 처리한다. 드론에 보낼 명령(command())이 생겼으면 true (Track).
  bool on_packet(const WatchPacket& pkt, double now) noexcept;
  // 입력 끊김 감시. 보낼 명령이 있으면 true (Hold / Land / Stop).
  bool on_tick(double now) noexcept;
  // 지금 손 방향을 정면으로. Stop / Land 상태도 이걸로 풀려 다시 무장한다.
  void request_calibration() noexcept;

  const Command& command() const noexcept { return cmd_; }
  const LogicOutput& logic() const noexcept { return logic_.output(); }
  FlightMode mode() const noexcept { return mode_; }
  const BrainConfig& config() const noexcept { return cfg_; }

 private:
  void emit(FlightMode mode, double now, const Vec3& pos, std::uint32_t flags) noexcept;
  double take_dt(double now) noexcept;

  BrainConfig cfg_;
  AttitudeFilter attitude_;
  SwordLogic logic_;
  OneEuro3D one_euro_;
  SafetyFilter safety_;
  FlightMode mode_ = FlightMode::Idle;
  double last_input_ = 0.0;  // 마지막으로 자세가 있는 패킷을 받은 시각
  bool has_last_t_ms_ = false;
  long long last_t_ms_ = 0;
  bool has_last_cmd_ = false;
  double last_cmd_t_ = 0.0;
  Command cmd_;
};

}  // namespace uav_sword
