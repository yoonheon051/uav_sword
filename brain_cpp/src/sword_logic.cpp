#include "uav_sword/sword_logic.hpp"

#include <algorithm>
#include <cmath>

namespace uav_sword {

SwordLogic::SwordLogic(const LogicConfig& cfg) noexcept : cfg_(cfg) {
  // 왼손에 차면 3시 방향(+X)이 손끝, 오른손이면 9시 방향(-X)
  forearm_ = cfg_.hand == Hand::Left ? Vec3{1.0, 0.0, 0.0} : Vec3{-1.0, 0.0, 0.0};
  target_ = cfg_.home;
  out_.target = target_;
  out_.raw_target = target_;
}

void SwordLogic::set_drawn(double now, bool drawn, bool by_button) noexcept {
  if (drawn == drawn_) return;
  drawn_ = drawn;
  thrust_until_ = 0.0;
  gesture_block_until_ = now + cfg_.gesture_cooldown;
  if (drawn) {
    out_.events |= by_button ? kEvDrawButton : kEvDrawFlick;
  } else {
    out_.events |= by_button ? kEvSheathButton : kEvSheathPull;
  }
}

const LogicOutput& SwordLogic::update(const WatchPacket& pkt, double now) noexcept {
  out_.events = 0;
  out_.has_metric = false;

  if (has_last_seq_ && pkt.seq > last_seq_ + 1) lost_ += pkt.seq - last_seq_ - 1;
  if (has_last_seq_ && pkt.seq < last_seq_) lost_ = 0;  // 워치 앱을 다시 시작함
  last_seq_ = pkt.seq;
  has_last_seq_ = true;
  out_.lost = lost_;

  const Quat& q = pkt.q;
  if (norm2(q) < 0.5) {
    out_.attitude_valid = false;
    return out_;  // 자세 값이 아직 없음
  }
  out_.attitude_valid = true;
  const Vec3 d_world = rotate(q, forearm_);

  if (calibrate_next_) {
    // 지금 손이 가리키는 수평 방향을 '정면(+X)'으로
    yaw0_ = std::atan2(d_world.y, d_world.x);
    has_yaw0_ = true;
    calibrate_next_ = false;
    out_.events |= kEvCalib;
  }

  Vec3 d = rotate_z(d_world, -yaw0_);
  double n = norm(d);
  if (n == 0.0) n = 1.0;
  d = Vec3{d.x / n, d.y / n, d.z / n};
  direction_ = d;

  // 워치 버튼: 값이 바뀔 때마다 발검 <-> 회수
  const bool button = pkt.drawn;
  if (!has_button_prev_) {
    drawn_ = button;
  } else if (button != button_prev_) {
    set_drawn(now, !drawn_, true);
  }
  button_prev_ = button;
  has_button_prev_ = true;

  double metric = 0.0;
  double base_t = 0.0, base_p = 0.0;
  if (pkt.has_raw) {
    // 자이로로 워치 좌표의 중력 방향을 돌려가며 추적: dg/dt = -w x g, 원본 가속도 쪽으로 천천히 보정
    double dt = 0.01;
    if (has_last_t_ms_) {
      dt = std::min(std::max(static_cast<double>(pkt.t_ms - last_t_ms_) / 1000.0, 0.001), 0.1);
    }
    last_t_ms_ = pkt.t_ms;
    has_last_t_ms_ = true;
    Vec3 g = has_grav_ ? grav_dev_ : pkt.raw;
    const Vec3& w = pkt.gyro;
    const Vec3 wxg{w.y * g.z - w.z * g.y, w.z * g.x - w.x * g.z, w.x * g.y - w.y * g.x};
    g = Vec3{g.x - dt * wxg.x, g.y - dt * wxg.y, g.z - dt * wxg.z};
    g = lerp(g, pkt.raw, dt / (cfg_.gravity_tau + dt));
    grav_dev_ = g;
    has_grav_ = true;
    const Vec3 lin_dev = pkt.raw - g;
    const double forward_accel = dot(lin_dev, forearm_);
    vel_ = vel_ * std::exp(-dt / cfg_.vel_tau) + forward_accel * dt;
    metric = vel_;
    base_t = cfg_.thrust_vel;
    base_p = cfg_.pull_vel;
  } else {
    const Vec3 lin_world = rotate_z(rotate(q, pkt.lin), -yaw0_);
    metric = dot(lin_world, d);
    base_t = cfg_.thrust_accel_lin;
    base_p = cfg_.pull_accel_lin;
  }

  if (cfg_.mode == GestureMode::Pitch) {
    // 팔 각도의 변화 속도. 내릴 때(내지르기) +, 올릴 때(당기기) -
    const double t_s = static_cast<double>(pkt.t_ms) / 1000.0;
    const double pitch = std::asin(std::max(-1.0, std::min(1.0, d.z))) * kRadToDeg;
    pitch_hist_.push_back({t_s, pitch});
    while (!pitch_hist_.empty() && t_s - pitch_hist_.front().t_s > 0.5) pitch_hist_.pop_front();
    double rate = 0.0;
    for (std::size_t i = 0; i < pitch_hist_.size(); ++i) {
      const PitchSample& s = pitch_hist_[i];
      if (t_s - s.t_s <= cfg_.pitch_window) {
        if (t_s - s.t_s > 0.03) rate = (pitch - s.pitch_deg) / (t_s - s.t_s);
        break;
      }
    }
    metric = -rate;
    base_t = base_p = cfg_.pitch_flick;
  }
  const double thrust_th = cfg_.has_thrust_override ? cfg_.thrust_override : base_t;
  const double pull_th = cfg_.has_pull_override ? cfg_.pull_override : base_p;
  out_.has_metric = true;
  out_.metric = metric;
  const double gyro_mag = norm(pkt.gyro);

  if (now > gesture_block_until_) {
    if (!drawn_ && metric > thrust_th) {
      set_drawn(now, true, false);  // 회수 상태에서 내지르기 -> 발검
    } else if (drawn_ && metric > thrust_th) {
      thrust_until_ = now + cfg_.thrust_time;
      gesture_block_until_ = thrust_until_ + 0.2;
      out_.events |= kEvThrust;
    } else if (drawn_ && metric < -pull_th) {
      set_drawn(now, false, false);  // 당기기 -> 회수
    } else if (drawn_ && gyro_mag > cfg_.slash_gyro) {
      gesture_block_until_ = now + 0.4;
      out_.events |= kEvSlash;
    }
  }

  Vec3 raw;
  if (drawn_) {
    const double reach = now < thrust_until_ ? cfg_.thrust_reach : cfg_.reach;
    raw = Vec3{cfg_.shoulder.x + d.x * reach, cfg_.shoulder.y + d.y * reach, cfg_.shoulder.z + d.z * reach};
    raw.z = std::max(raw.z, cfg_.floor_z);
  } else {
    raw = cfg_.home;
  }
  target_ = lerp(target_, raw, cfg_.smooth);

  out_.drawn = drawn_;
  out_.thrusting = now < thrust_until_;
  out_.direction = direction_;
  out_.raw_target = raw;
  out_.target = target_;
  out_.yaw_deg = std::atan2(d.y, d.x) * kRadToDeg;
  return out_;
}

}  // namespace uav_sword
