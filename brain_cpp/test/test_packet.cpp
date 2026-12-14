#include <gtest/gtest.h>

#include <cstring>
#include <string>

#include "uav_sword/packet.hpp"
#include "uav_sword/recording.hpp"

using namespace uav_sword;

namespace {
bool parse(const std::string& s, WatchPacket& p) { return parse_packet(s.data(), s.size(), p); }
}  // namespace

TEST(Packet, Igeo2AllFields) {
  WatchPacket p;
  ASSERT_TRUE(parse("IGEO2,42,1234,0.9,0.1,0.2,0.3,1.5,-2.5,3.25,0.1,0.2,0.3,1,9.0,-0.5,0.25\n", p));
  EXPECT_EQ(p.seq, 42);
  EXPECT_EQ(p.t_ms, 1234);
  EXPECT_DOUBLE_EQ(p.q.w, 0.9);
  EXPECT_DOUBLE_EQ(p.q.z, 0.3);
  EXPECT_DOUBLE_EQ(p.gyro.y, -2.5);
  EXPECT_DOUBLE_EQ(p.lin.z, 0.3);
  EXPECT_TRUE(p.drawn);
  EXPECT_TRUE(p.has_raw);
  EXPECT_DOUBLE_EQ(p.raw.x, 9.0);
  EXPECT_DOUBLE_EQ(p.raw.z, 0.25);
}

TEST(Packet, Igeo1HasNoRaw) {
  WatchPacket p;
  ASSERT_TRUE(parse("IGEO1,1,10,1,0,0,0,0,0,0,0,0,0,0", p));
  EXPECT_FALSE(p.has_raw);
  EXPECT_FALSE(p.drawn);
}

TEST(Packet, PythonIntTruncation) {
  // Python: int(float("7.9")) == 7, int(float("-0.5")) == 0, bool(int(0.6)) == False
  WatchPacket p;
  ASSERT_TRUE(parse("IGEO1,7.9,100.7,1,0,0,0,0,0,0,0,0,0,0.6", p));
  EXPECT_EQ(p.seq, 7);
  EXPECT_EQ(p.t_ms, 100);
  EXPECT_FALSE(p.drawn);
}

TEST(Packet, WhitespaceLikePythonStrip) {
  WatchPacket p;
  EXPECT_TRUE(parse("  IGEO1,1,10,1,0,0,0,0,0,0,0,0,0,0 \r\n", p));
  EXPECT_TRUE(parse("IGEO1,1, 10 ,1,0,0,0,0,0,0,0,0,0,0", p));  // float(" 10 ") 도 됨
}

TEST(Packet, Rejects) {
  WatchPacket p;
  EXPECT_FALSE(parse("", p));
  EXPECT_FALSE(parse("HELLO,1,2,3", p));
  EXPECT_FALSE(parse("IGEO1,1,10,1,0,0,0,0,0,0,0,0,0", p));        // 13칸
  EXPECT_FALSE(parse("IGEO1,1,10,1,0,0,0,0,0,0,0,0,0,0,", p));     // 끝 쉼표 -> 15칸
  EXPECT_FALSE(parse("IGEO2,1,10,1,0,0,0,0,0,0,0,0,0,0", p));      // IGEO2 인데 14칸
  EXPECT_FALSE(parse("IGEO1,1,10,1,0,0,0,0,0,0,0,0,0,0,1,2,3", p));  // IGEO1 인데 17칸
  EXPECT_FALSE(parse("IGEO1,1,10,1,0,0,x,0,0,0,0,0,0,0", p));
  EXPECT_FALSE(parse("IGEO1,1,10,1,0,0,,0,0,0,0,0,0,0", p));
  EXPECT_FALSE(parse("igeo1,1,10,1,0,0,0,0,0,0,0,0,0,0", p));
  EXPECT_FALSE(parse("IGEO1,1,10,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0", p));
}

// Python 판은 nan/inf 를 받는다. 드론으로 가는 C++ 판은 일부러 버린다.
TEST(Packet, RejectsNonFiniteOnPurpose) {
  WatchPacket p;
  EXPECT_FALSE(parse("IGEO1,1,10,nan,0,0,0,0,0,0,0,0,0,0", p));
  EXPECT_FALSE(parse("IGEO1,1,10,1,0,0,0,inf,0,0,0,0,0,0", p));
  EXPECT_FALSE(parse("IGEO2,1,10,1,0,0,0,0,0,0,0,0,0,0,1e999,0,0", p));
}

TEST(Packet, FailureLeavesOutputUntouched) {
  WatchPacket p;
  p.seq = 99;
  EXPECT_FALSE(parse("IGEO1,1,10,1,0,0,0,0,0,0,0,0,0,x", p));
  EXPECT_EQ(p.seq, 99);
}

TEST(Recording, ParseLines) {
  RecordLine r;
  const std::string a = "5010.250;IGEO1,1,10,1,0,0,0,0,0,0,0,0,0,0\r\n";
  ASSERT_TRUE(parse_record_line(a.data(), a.size(), r));
  EXPECT_DOUBLE_EQ(r.rx_s, 5.01025);
  EXPECT_FALSE(r.calibrate);
  EXPECT_EQ(std::string(r.text, r.len), "IGEO1,1,10,1,0,0,0,0,0,0,0,0,0,0");
  const std::string b = "6000;CALIBRATE";
  ASSERT_TRUE(parse_record_line(b.data(), b.size(), r));
  EXPECT_TRUE(r.calibrate);
  const std::string c = "abc;IGEO1";
  EXPECT_FALSE(parse_record_line(c.data(), c.size(), r));
  const std::string d = "no separator";
  EXPECT_FALSE(parse_record_line(d.data(), d.size(), r));
}
