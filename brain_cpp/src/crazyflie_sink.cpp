#include "crazyflie_sink.hpp"

#include <cstring>

#include <crazyflieLinkCpp/Connection.h>

#include "uav_sword/crtp.hpp"

namespace uav_sword {

namespace cfl = bitcraze::crazyflieLinkCpp;

struct CrazyflieSink::Impl {
  explicit Impl(const std::string& uri) : con(uri) {}
  cfl::Connection con;
};

namespace {
cfl::Packet to_packet(const crtp::Frame& f) {
  cfl::Packet p;  // 머리 바이트 0xFF 로 시작 -> 링크 비트(3<<2)가 켜진 상태에서 포트·채널만 바꾼다
  p.setPort(f.port);
  p.setChannel(f.channel);
  p.setPayloadSize(f.size);
  std::memcpy(p.payload(), f.payload, f.size);
  return p;
}
}  // namespace

CrazyflieSink::CrazyflieSink(const std::string& uri, const ArenaFrame& frame)
    : impl_(std::make_unique<Impl>(uri)), frame_(frame) {}

CrazyflieSink::~CrazyflieSink() {
  // 끝날 때는 언제나 모터 정지를 보낸다
  try {
    impl_->con.send(to_packet(crtp::stop_setpoint()));
  } catch (...) {
  }
}

void CrazyflieSink::send(const Command& cmd) noexcept {
  try {
    switch (cmd.mode) {
      case FlightMode::Idle:
        return;
      case FlightMode::Stop:
        if (!stopped_) {
          impl_->con.send(to_packet(crtp::stop_setpoint()));
          stopped_ = true;
        }
        return;
      case FlightMode::Track:
      case FlightMode::Hold:
      case FlightMode::Land: {
        stopped_ = false;
        const Vec3 p = to_arena(cmd.pos, frame_);
        const double yaw = yaw_to_arena(cmd.yaw_deg, frame_);
        impl_->con.send(to_packet(crtp::position_setpoint(static_cast<float>(p.x), static_cast<float>(p.y),
                                                          static_cast<float>(p.z), static_cast<float>(yaw))));
        return;
      }
    }
  } catch (...) {
    ++send_errors_;
  }
}

}  // namespace uav_sword
