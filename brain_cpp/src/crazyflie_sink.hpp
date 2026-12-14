// Crazyflie 백엔드 (crazyflie-link-cpp). CMake 에서 -DBRAIN_WITH_CRAZYFLIE=ON 일 때만 빌드된다.
//
// 실제 Crazyflie 로는 아직 날려 보지 않았다 (README 확인 상태 표 참고).
// 전제: Crazyflie 2.x + 위치 추적(Lighthouse 또는 Loco/Flow)이 켜져 있고 추정기가 위치를 알고 있다.
#pragma once

#include <memory>
#include <string>

#include "uav_sword/command.hpp"

namespace uav_sword {

class CrazyflieSink : public CommandSink {
 public:
  // uri 예: "radio://0/80/2M/E7E7E7E7E7". 연결에 실패하면 예외 (루프 밖, 시작할 때만).
  CrazyflieSink(const std::string& uri, const ArenaFrame& frame);
  ~CrazyflieSink() override;
  void send(const Command& cmd) noexcept override;
  const char* name() const noexcept override { return "crazyflie"; }
  unsigned long long send_errors() const noexcept { return send_errors_; }

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  ArenaFrame frame_;
  bool stopped_ = false;
  unsigned long long send_errors_ = 0;
};

}  // namespace uav_sword
