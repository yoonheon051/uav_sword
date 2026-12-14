// 드론 없이 쓰는 명령 출력: 모의 드론, CSV 기록, 여러 곳으로 나눠 보내기.
#pragma once

#include <array>
#include <cstdint>
#include <cstdio>

#include "uav_sword/command.hpp"
#include "uav_sword/safety.hpp"

namespace uav_sword {

// 모의 드론: 위치 명령을 1차 지연(tau)으로 따라가는 점 질량. 기본 백엔드.
// 실제 비행 역학이 아니다. '명령이 울타리·속도·몸 둘레를 지키는가'와 '멈출 때 제대로 내려앉는가'를 보는 용도.
struct SimStats {
  std::uint64_t sent[5] = {0, 0, 0, 0, 0};  // FlightMode 별 받은 명령 수
  double max_cmd_speed = 0.0;               // 위치 명령이 움직인 최대 속도 (m/s)
  double max_cmd_vz = 0.0;
  double min_user_dist = 1e9;               // 위치 명령과 사용자 축(x=y=0) 사이 최소 수평 거리 (공중일 때)
  std::uint64_t fence_violations = 0;       // 울타리 밖 위치 명령 수 (착륙 하강·이륙 중 바닥 아래 높이는 제외)
  double max_track_err = 0.0;               // 모의 드론과 명령 사이 최대 거리
  double path_len = 0.0;                    // 모의 드론이 날아간 거리
};

class SimDrone : public CommandSink {
 public:
  explicit SimDrone(const SafetyConfig& fence, double tau = 0.15) noexcept;
  void send(const Command& cmd) noexcept override;
  const char* name() const noexcept override { return "sim"; }
  const Vec3& position() const noexcept { return pos_; }
  bool motors_on() const noexcept { return motors_; }
  const SimStats& stats() const noexcept { return stats_; }

 private:
  SafetyConfig fence_;
  double tau_;
  Vec3 pos_;
  bool motors_ = false;
  bool has_last_ = false;
  double last_t_ = 0.0;
  Vec3 last_cmd_;
  SimStats stats_;
};

// CSV 기록. 줄마다 snprintf 로 스택 버퍼에 쓰고, 파일 버퍼(64 KiB)는 처음에 한 번 잡는다.
class CsvSink : public CommandSink {
 public:
  // file 은 호출자가 열고 닫는다 (nullptr 이면 아무것도 안 함)
  explicit CsvSink(std::FILE* file) noexcept;
  void send(const Command& cmd) noexcept override;
  const char* name() const noexcept override { return "csv"; }
  static const char* header() noexcept;

 private:
  std::FILE* file_;
  std::array<char, 1 << 16> buf_{};
};

// 최대 4곳으로 같은 명령을 보낸다
class FanoutSink : public CommandSink {
 public:
  void add(CommandSink* s) noexcept {
    if (n_ < sinks_.size() && s) sinks_[n_++] = s;
  }
  void send(const Command& cmd) noexcept override {
    for (std::size_t i = 0; i < n_; ++i) sinks_[i]->send(cmd);
  }
  const char* name() const noexcept override { return "fanout"; }

 private:
  std::array<CommandSink*, 4> sinks_{};
  std::size_t n_ = 0;
};

}  // namespace uav_sword
