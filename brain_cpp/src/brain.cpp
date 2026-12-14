#include "uav_sword/brain.hpp"

#include <algorithm>

namespace uav_sword {

const char* to_string(FlightMode m) noexcept {
  switch (m) {
    case FlightMode::Idle: return "idle";
    case FlightMode::Track: return "track";
    case FlightMode::Hold: return "hold";
    case FlightMode::Land: return "land";
    case FlightMode::Stop: return "stop";
  }
  return "?";
}

Brain::Brain(const BrainConfig& cfg) noexcept
    : cfg_(cfg), attitude_(cfg.attitude), logic_(cfg.logic), one_euro_(cfg.one_euro), safety_(cfg.safety) {
  cmd_.pos = cfg.safety.start_pos;
  cmd_.desired = cfg.safety.start_pos;
}

void Brain::request_calibration() noexcept {
  logic_.request_calibration();
  if (mode_ == FlightMode::Stop || mode_ == FlightMode::Land) {
    // 다시 무장: 지금 위치에서부터 이어서 (착륙 중이면 그 높이에서, 멈췄으면 바닥에서)
    mode_ = FlightMode::Idle;
    one_euro_.reset();
  }
}

double Brain::take_dt(double now) noexcept {
  const double dt = has_last_cmd_ ? now - last_cmd_t_ : 0.0;
  has_last_cmd_ = true;
  last_cmd_t_ = now;
  return std::max(0.0, dt);
}

void Brain::emit(FlightMode mode, double now, const Vec3& pos, std::uint32_t flags) noexcept {
  mode_ = mode;
  cmd_.mode = mode;
  cmd_.t = now;
  cmd_.pos = pos;
  cmd_.flags = flags;
}

bool Brain::on_packet(const WatchPacket& pkt_in, double now) noexcept {
  // 자세: 워치 값을 그대로 쓰거나 자이로와 섞는다
  WatchPacket pkt = pkt_in;
  double dt_watch = 0.01;
  if (has_last_t_ms_) {
    dt_watch = std::min(std::max(static_cast<double>(pkt.t_ms - last_t_ms_) / 1000.0, 0.001), 0.1);
  }
  last_t_ms_ = pkt.t_ms;
  has_last_t_ms_ = true;
  pkt.q = attitude_.update(pkt.q, pkt.gyro, dt_watch);

  const LogicOutput& lo = logic_.update(pkt, now);
  cmd_.events = lo.events;
  cmd_.drawn = lo.drawn;
  cmd_.thrusting = lo.thrusting;

  if (!lo.attitude_valid) {
    // 자세 값이 없는 패킷은 '입력 없음'과 같다. 감시(on_tick)가 처리한다.
    return false;
  }
  last_input_ = now;

  if (mode_ == FlightMode::Stop || mode_ == FlightMode::Land) {
    // 착륙·정지는 정면 보정을 다시 할 때까지 풀지 않는다 (손이 우연히 움직여 다시 뜨지 않게)
    return false;
  }
  if (mode_ == FlightMode::Idle) {
    if (!logic_.calibrated()) return false;
    // 무장: 드론이 지금 있는 곳(처음엔 start_pos)에서 출발
    one_euro_.reset();
    has_last_cmd_ = false;
  }

  Vec3 desired = lo.target;
  if (cfg_.smoothing == Smoothing::OneEuro) desired = one_euro_.filter(lo.raw_target, dt_watch);
  cmd_.desired = desired;
  cmd_.yaw_deg = lo.yaw_deg;
  std::uint32_t flags = 0;
  const double dt = take_dt(now);
  const Vec3 pos = safety_.step(desired, dt, flags);
  emit(FlightMode::Track, now, pos, flags);
  return true;
}

bool Brain::on_tick(double now) noexcept {
  cmd_.events = 0;
  switch (mode_) {
    case FlightMode::Idle:
      return false;
    case FlightMode::Stop:
      emit(FlightMode::Stop, now, safety_.position(), 0);
      return true;
    case FlightMode::Land: {
      const Vec3 pos = safety_.step_land(take_dt(now));
      if (pos.z <= cfg_.safety.land_z) {
        emit(FlightMode::Stop, now, pos, 0);
      } else {
        emit(FlightMode::Land, now, pos, 0);
      }
      return true;
    }
    case FlightMode::Track:
    case FlightMode::Hold: {
      const double quiet = now - last_input_;
      if (quiet > cfg_.safety.land_after) {
        const Vec3 pos = safety_.step_land(take_dt(now));
        emit(FlightMode::Land, now, pos, 0);
        return true;
      }
      if (quiet > cfg_.safety.hold_after) {
        std::uint32_t flags = 0;
        // 제자리: 원하는 위치 = 지금 위치 (속도 0)
        const Vec3 pos = safety_.step(safety_.position(), take_dt(now), flags);
        cmd_.desired = pos;
        emit(FlightMode::Hold, now, pos, flags);
        return true;
      }
      return false;  // 패킷이 잘 오고 있다. on_packet 이 명령을 낸다
    }
  }
  return false;
}

}  // namespace uav_sword
