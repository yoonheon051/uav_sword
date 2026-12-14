// 1단계 pc/receiver.py 의 SwordState.update 를 그대로 옮긴 것.
// 손이 가리키는 방향 · 손동작(발검/찌르기/베기/회수) 판정 · 검 목표 위치(저역 통과)를 계산한다.
//
// 다른 점
//  - 시각(now, s)을 인자로 받는다 (Python 판은 안에서 time.monotonic() 을 부른다). 시험과 녹화 재생을 결정적으로 하려고.
//  - 사건은 문자열 대신 비트(EventBits)로 돌려준다.
//  - pitch 기록은 고정 크기 원형 버퍼(256칸)다. 0.5 s 안에 패킷이 256개 넘게 오면(512 Hz 초과) 오래된 것부터 버린다.
//  - 화면용 값(fwd_hist, rate_hz)은 계산하지 않는다.
#pragma once

#include <cstdint>

#include "uav_sword/packet.hpp"
#include "uav_sword/ring.hpp"
#include "uav_sword/vec.hpp"

namespace uav_sword {

enum class Hand { Left, Right };
enum class GestureMode { Pitch, Velocity };

// receiver.py SwordState 맨 위 상수와 같은 기본값
struct LogicConfig {
  Hand hand = Hand::Left;
  GestureMode mode = GestureMode::Pitch;
  bool has_thrust_override = false;  // --thrust
  double thrust_override = 0.0;
  bool has_pull_override = false;  // --pull
  double pull_override = 0.0;

  Vec3 shoulder{0.0, 0.0, 1.4};
  Vec3 home{0.3, -0.5, 1.0};
  double reach = 1.5;
  double thrust_reach = 3.0;
  double thrust_time = 0.5;
  double thrust_vel = 0.8;
  double pull_vel = 0.8;
  double vel_tau = 0.3;
  double pitch_flick = 120.0;
  double pitch_window = 0.12;
  double thrust_accel_lin = 3.0;
  double pull_accel_lin = 3.0;
  double gravity_tau = 1.0;
  double slash_gyro = 7.0;
  double gesture_cooldown = 0.7;
  double smooth = 0.25;
  double floor_z = 0.3;  // 바닥 아래로 못 가게
};

enum EventBits : std::uint32_t {
  kEvCalib = 1u << 0,         // 정면 보정
  kEvDrawButton = 1u << 1,    // 발검 (버튼)
  kEvSheathButton = 1u << 2,  // 회수 (버튼)
  kEvDrawFlick = 1u << 3,     // 발검 (내지르기)
  kEvSheathPull = 1u << 4,    // 회수 (당기기)
  kEvThrust = 1u << 5,        // 찌르기
  kEvSlash = 1u << 6,         // 베기
};

struct LogicOutput {
  bool attitude_valid = false;  // 자세 값이 있어 계산했는가 (없으면 나머지는 직전 값)
  bool drawn = false;
  bool thrusting = false;
  Vec3 direction{1.0, 0.0, 0.0};  // 보정된 세계 좌표 손끝 방향 (단위 벡터)
  Vec3 raw_target;                // 저역 통과 전 목표 위치
  Vec3 target;                    // receiver.py setpoint (저역 통과 후)
  double yaw_deg = 0.0;           // 검끝 방향
  bool has_metric = false;
  double metric = 0.0;            // 판정에 쓴 값 (+ 내지르기 / - 당기기)
  std::int64_t lost = 0;          // 손실 패킷 수
  std::uint32_t events = 0;       // 이번 패킷에서 생긴 사건 (EventBits)
};

class SwordLogic {
 public:
  explicit SwordLogic(const LogicConfig& cfg = LogicConfig{}) noexcept;

  void request_calibration() noexcept { calibrate_next_ = true; }
  // now: 패킷을 받은 시각 (s, 단조 시계)
  const LogicOutput& update(const WatchPacket& pkt, double now) noexcept;
  const LogicOutput& output() const noexcept { return out_; }
  const LogicConfig& config() const noexcept { return cfg_; }
  bool calibrated() const noexcept { return has_yaw0_; }

 private:
  void set_drawn(double now, bool drawn, bool by_button) noexcept;

  struct PitchSample {
    double t_s;
    double pitch_deg;
  };

  LogicConfig cfg_;
  Vec3 forearm_;
  bool calibrate_next_ = true;
  bool has_yaw0_ = false;
  double yaw0_ = 0.0;
  bool has_last_seq_ = false;
  std::int64_t last_seq_ = 0;
  std::int64_t lost_ = 0;
  Vec3 direction_{1.0, 0.0, 0.0};
  Vec3 target_;
  bool drawn_ = false;
  bool has_button_prev_ = false;
  bool button_prev_ = false;
  double thrust_until_ = 0.0;
  double gesture_block_until_ = 0.0;
  bool has_grav_ = false;
  Vec3 grav_dev_;
  bool has_last_t_ms_ = false;
  std::int64_t last_t_ms_ = 0;
  double vel_ = 0.0;
  Ring<PitchSample, 256> pitch_hist_;
  LogicOutput out_;
};

}  // namespace uav_sword
