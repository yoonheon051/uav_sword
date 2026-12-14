#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "test_util.hpp"
#include "uav_sword/brain.hpp"
#include "uav_sword/sinks.hpp"

using namespace uav_sword;

// ------------------------------------------------------------------ 안전 울타리

TEST(Safety, ClampsToFence) {
  SafetyFilter s;
  s.reset({1.0, 0.0, 1.0});
  std::uint32_t flags = 0;
  const Vec3 c = s.confine({10.0, -10.0, 5.0}, flags);
  EXPECT_DOUBLE_EQ(c.x, 3.5);
  EXPECT_DOUBLE_EQ(c.y, -3.0);
  EXPECT_DOUBLE_EQ(c.z, 2.5);
  EXPECT_TRUE(flags & kCmdFenceClamped);
}

TEST(Safety, FloorIsFenceMinZ) {
  SafetyFilter s;
  std::uint32_t flags = 0;
  EXPECT_DOUBLE_EQ(s.confine({1.0, 1.0, -2.0}, flags).z, 0.3);
}

TEST(Safety, SpeedLimit) {
  SafetyConfig c;
  SafetyFilter s(c);
  s.reset({1.0, 0.0, 1.0});
  for (int k = 0; k < 100; ++k) {
    const Vec3 before = s.position();
    std::uint32_t flags = 0;
    const Vec3 p = s.step({3.0, 2.0, 2.0}, 0.01, flags);
    EXPECT_LE(norm(p - before), c.v_max * 0.01 + 1e-12);
    EXPECT_LE(std::fabs(p.z - before.z), c.vz_max * 0.01 + 1e-12);
  }
}

TEST(Safety, NeverPassesThroughUser) {
  // 정면(2,0)에서 등 뒤(-2,0)로 손을 휙 돌려도 위치 명령은 사용자 몸 둘레(0.5 m)를 돌아간다
  SafetyConfig c;
  SafetyFilter s(c);
  s.reset({2.0, 0.0, 1.4});
  double min_h = 1e9;
  for (int k = 0; k < 500; ++k) {
    std::uint32_t flags = 0;
    const Vec3 before = s.position();
    const Vec3 p = s.step({-2.0, 0.0, 1.4}, 0.01, flags);
    min_h = std::min(min_h, std::hypot(p.x, p.y));
    EXPECT_LE(norm(p - before), c.v_max * 0.01 + 1e-9);
  }
  EXPECT_GE(min_h, c.keepout_radius - 1e-9);
  EXPECT_NEAR(s.position().x, -2.0, 1e-6);
}

TEST(Safety, RejectsNonFinite) {
  SafetyFilter s;
  s.reset({1.0, 0.0, 1.0});
  std::uint32_t flags = 0;
  const Vec3 p = s.step({std::numeric_limits<double>::quiet_NaN(), 0.0, 1.0}, 0.01, flags);
  EXPECT_TRUE(flags & kCmdRejectedNonFinite);
  EXPECT_DOUBLE_EQ(p.x, 1.0);
}

TEST(Arena, Transform) {
  ArenaFrame f{{1.0, 2.0, 0.0}, 90.0};
  const Vec3 p = to_arena({1.0, 0.0, 1.5}, f);  // 사용자 정면 1 m -> 비행장 +Y 방향
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 3.0, 1e-12);
  EXPECT_NEAR(p.z, 1.5, 1e-12);
  EXPECT_NEAR(yaw_to_arena(100.0, f), -170.0, 1e-12);
}

// ------------------------------------------------------------------ 두뇌

namespace {
WatchPacket level_packet(std::int64_t seq, bool drawn = false) {
  // 손끝(+X)이 세계 +X 를 수평으로 가리킴
  WatchPacket p;
  p.seq = seq;
  p.t_ms = seq * 10;
  p.q = {1, 0, 0, 0};
  p.drawn = drawn;
  return p;
}
}  // namespace

TEST(Brain, ArmsOnFirstAttitudeAndTakesOffSlowly) {
  Brain b;
  WatchPacket empty = level_packet(0);
  empty.q = {0, 0, 0, 0};
  EXPECT_FALSE(b.on_packet(empty, 0.0));  // 자세 값 없음 -> 무장 안 함
  EXPECT_EQ(b.mode(), FlightMode::Idle);
  EXPECT_FALSE(b.on_tick(0.005));

  ASSERT_TRUE(b.on_packet(level_packet(1), 0.01));
  EXPECT_EQ(b.mode(), FlightMode::Track);
  double prev_z = b.command().pos.z;
  EXPECT_DOUBLE_EQ(prev_z, 0.0);  // 바닥에서 출발
  for (int k = 2; k < 200; ++k) {
    ASSERT_TRUE(b.on_packet(level_packet(k), k * 0.01));
    const double z = b.command().pos.z;
    EXPECT_LE(z - prev_z, b.config().safety.vz_max * 0.01 + 1e-12);
    prev_z = z;
  }
  EXPECT_NEAR(b.command().pos.z, 1.0, 0.02);  // 회수 위치 높이
}

TEST(Brain, ButtonDrawsAndTargetsPointedDirection) {
  BrainConfig cfg;
  cfg.smoothing = Smoothing::Lerp;
  Brain b(cfg);
  for (int k = 0; k < 100; ++k) b.on_packet(level_packet(k), k * 0.01);
  for (int k = 100; k < 400; ++k) b.on_packet(level_packet(k, true), k * 0.01);
  EXPECT_TRUE(b.command().drawn);
  // 어깨(0,0,1.4) + 정면 1.5 m
  EXPECT_NEAR(b.command().pos.x, 1.5, 0.01);
  EXPECT_NEAR(b.command().pos.y, 0.0, 0.01);
  EXPECT_NEAR(b.command().pos.z, 1.4, 0.01);
}

TEST(Brain, LerpModeDesiredEqualsPhase1Setpoint) {
  BrainConfig cfg;
  cfg.smoothing = Smoothing::Lerp;
  Brain b(cfg);
  for (int k = 0; k < 50; ++k) {
    b.on_packet(level_packet(k, k > 20), k * 0.01);
    EXPECT_EQ(b.command().desired.x, b.logic().target.x);
    EXPECT_EQ(b.command().desired.z, b.logic().target.z);
  }
}

TEST(Brain, WatchdogHoldThenLandThenStop) {
  Brain b;
  double t = 0.0;
  for (int k = 0; k < 300; ++k, t += 0.01) b.on_packet(level_packet(k), t);
  const Vec3 last = b.command().pos;
  // 0.2 s 조용: 아직 Track (보낼 것 없음)
  double tt = t;
  for (; tt < t + 0.2; tt += 0.01) EXPECT_FALSE(b.on_tick(tt));
  // 0.25 s 넘으면 제자리
  for (; tt < t + 1.9; tt += 0.01) {
    if (b.on_tick(tt)) {
      EXPECT_EQ(b.command().mode, FlightMode::Hold);
      EXPECT_NEAR(norm(b.command().pos - last), 0.0, 1e-9);
    }
  }
  EXPECT_EQ(b.mode(), FlightMode::Hold);
  // 2 s 넘으면 착륙: 수평은 그대로, 천천히 내려감
  double prev_z = last.z;
  int guard = 0;
  while (b.mode() != FlightMode::Stop && guard++ < 2000) {
    tt += 0.01;
    ASSERT_TRUE(b.on_tick(tt));
    const Command& c = b.command();
    EXPECT_NEAR(c.pos.x, last.x, 1e-9);
    EXPECT_LE(prev_z - c.pos.z, b.config().safety.land_speed * 0.01 + 1e-9);
    prev_z = c.pos.z;
  }
  EXPECT_EQ(b.mode(), FlightMode::Stop);
  EXPECT_LE(b.command().pos.z, b.config().safety.land_z);

  // 패킷이 다시 와도 정지 상태 유지 (손이 우연히 움직여 다시 뜨지 않게)
  EXPECT_FALSE(b.on_packet(level_packet(1000), tt + 0.01));
  EXPECT_EQ(b.mode(), FlightMode::Stop);
  // 정면 보정을 다시 하면 무장
  b.request_calibration();
  EXPECT_TRUE(b.on_packet(level_packet(1001), tt + 0.02));
  EXPECT_EQ(b.mode(), FlightMode::Track);
}

TEST(Brain, ResumesTrackingAfterShortDropout) {
  Brain b;
  double t = 0.0;
  for (int k = 0; k < 300; ++k, t += 0.01) b.on_packet(level_packet(k), t);
  for (double tt = t; tt < t + 0.5; tt += 0.01) b.on_tick(tt);
  EXPECT_EQ(b.mode(), FlightMode::Hold);
  EXPECT_TRUE(b.on_packet(level_packet(400), t + 0.5));
  EXPECT_EQ(b.mode(), FlightMode::Track);
}

// 합성 녹화를 두뇌 전체에 흘렸을 때 (자세·거르기 방식 모두) 안전 조건을 지키는지
TEST(Brain, RecordingsRespectSafetyInEveryMode) {
  for (const char* recname : {"igeo2_clean.rec", "igeo1_clean.rec", "igeo2_rough.rec"}) {
    const auto rec = testutil::load_recording(recname);
    for (auto att : {AttitudeMode::Watch, AttitudeMode::Fused}) {
      for (auto sm : {Smoothing::OneEuro, Smoothing::Lerp}) {
        SCOPED_TRACE(std::string(recname) + (att == AttitudeMode::Fused ? " fused" : " watch") +
                     (sm == Smoothing::Lerp ? " lerp" : " oneeuro"));
        BrainConfig cfg;
        cfg.attitude.mode = att;
        cfg.smoothing = sm;
        Brain b(cfg);
        SimDrone sim(cfg.safety);
        double next_tick = rec.recs.front().rx_s;
        std::uint32_t events = 0;
        for (const auto& r : rec.recs) {
          while (next_tick < r.rx_s) {
            if (b.on_tick(next_tick)) sim.send(b.command());
            next_tick += 0.01;
          }
          if (r.calibrate) {
            b.request_calibration();
            continue;
          }
          WatchPacket p;
          if (!parse_packet(r.text, r.len, p)) continue;
          if (b.on_packet(p, r.rx_s)) sim.send(b.command());
          events |= b.logic().events;
        }
        const double end = rec.recs.back().rx_s + 5.0;
        while (next_tick < end) {
          if (b.on_tick(next_tick)) sim.send(b.command());
          next_tick += 0.01;
        }
        const SimStats& s = sim.stats();
        EXPECT_GT(s.sent[static_cast<int>(FlightMode::Track)], 1000u);
        EXPECT_EQ(s.fence_violations, 0u);
        EXPECT_LE(s.max_cmd_speed, cfg.safety.v_max + 1e-6);
        EXPECT_GE(s.min_user_dist, cfg.safety.keepout_radius - 1e-6);
        EXPECT_EQ(b.mode(), FlightMode::Stop);  // 녹화가 끝나면 (입력 끊김) 내려앉아 멈춘다
        EXPECT_FALSE(sim.motors_on());
        EXPECT_TRUE(events & kEvDrawButton);
      }
    }
  }
}
