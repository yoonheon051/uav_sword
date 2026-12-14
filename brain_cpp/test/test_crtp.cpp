// Crazyflie CRTP 바이트 배치 (crazyflie-lib-python commander.py 와 같은지)
//   send_position_setpoint: struct.pack('<Bffff', 7, x, y, z, yaw)  port 7 ch 0
//   send_stop_setpoint:     struct.pack('<B', 0)                    port 7 ch 0
//   send_notify_setpoint_stop: struct.pack('<BI', 0, ms)            port 7 ch 1
#include <gtest/gtest.h>

#include <cstring>

#include "uav_sword/crtp.hpp"

using namespace uav_sword;

namespace {
float f32_at(const std::uint8_t* p) {
  const std::uint32_t u = static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
                          (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
  float f;
  std::memcpy(&f, &u, 4);
  return f;
}
}  // namespace

TEST(Crtp, Header) {
  EXPECT_EQ(crtp::header(7, 0), 0x7C);
  EXPECT_EQ(crtp::header(7, 1), 0x7D);
}

TEST(Crtp, PositionSetpoint) {
  const auto f = crtp::position_setpoint(1.5f, -0.25f, 1.0f, 90.0f);
  EXPECT_EQ(f.port, 7);
  EXPECT_EQ(f.channel, 0);
  ASSERT_EQ(f.size, 17);
  EXPECT_EQ(f.payload[0], 7);
  EXPECT_EQ(f32_at(f.payload + 1), 1.5f);
  EXPECT_EQ(f32_at(f.payload + 5), -0.25f);
  EXPECT_EQ(f32_at(f.payload + 9), 1.0f);
  EXPECT_EQ(f32_at(f.payload + 13), 90.0f);
  // 1.5f = 0x3FC00000 -> 리틀 엔디언 00 00 C0 3F
  EXPECT_EQ(f.payload[1], 0x00);
  EXPECT_EQ(f.payload[3], 0xC0);
  EXPECT_EQ(f.payload[4], 0x3F);
}

TEST(Crtp, Stop) {
  const auto f = crtp::stop_setpoint();
  EXPECT_EQ(f.port, 7);
  EXPECT_EQ(f.channel, 0);
  EXPECT_EQ(f.size, 1);
  EXPECT_EQ(f.payload[0], 0);
}

TEST(Crtp, NotifySetpointStop) {
  const auto f = crtp::notify_setpoint_stop(0x01020304);
  EXPECT_EQ(f.channel, 1);
  ASSERT_EQ(f.size, 5);
  EXPECT_EQ(f.payload[0], 0);
  EXPECT_EQ(f.payload[1], 0x04);
  EXPECT_EQ(f.payload[4], 0x01);
}
