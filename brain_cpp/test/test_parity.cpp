// 1단계 Python 판(pc/receiver.py)과 같은 입력 -> 같은 결과인지.
// 기준값은 test/make_golden.py 가 실제 receiver.py 를 돌려 만든다 (CI 에서 --check 로 최신인지도 본다).
#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <string>

#include "test_util.hpp"
#include "uav_sword/packet.hpp"
#include "uav_sword/sword_logic.hpp"

using namespace uav_sword;
using testutil::split;

namespace {

std::uint32_t parse_events(const std::string& s) {
  if (s == "-") return 0;
  static const std::map<std::string, std::uint32_t> m = {
      {"calib", kEvCalib},           {"draw_button", kEvDrawButton}, {"sheath_button", kEvSheathButton},
      {"draw_flick", kEvDrawFlick},  {"sheath_pull", kEvSheathPull}, {"thrust", kEvThrust},
      {"slash", kEvSlash},
  };
  std::uint32_t bits = 0;
  for (const auto& name : split(s, '+')) {
    auto it = m.find(name);
    EXPECT_NE(it, m.end()) << "모르는 사건 " << name;
    if (it != m.end()) bits |= it->second;
  }
  return bits;
}

struct Case {
  std::string name, recording, hand, mode, thrust, pull;
};

std::vector<Case> load_cases() {
  std::vector<Case> out;
  const auto lines = testutil::read_lines(testutil::data_path("cases.csv"));
  for (std::size_t i = 1; i < lines.size(); ++i) {
    if (lines[i].empty()) continue;
    const auto f = split(lines[i], ',');
    if (f.size() != 6) continue;
    out.push_back({f[0], f[1], f[2], f[3], f[4], f[5]});
  }
  return out;
}

void near_rel(double expected, double actual, double tol, const char* what, int line, int& bad) {
  const double scale = std::max(1.0, std::fabs(expected));
  if (!(std::fabs(expected - actual) <= tol * scale)) {
    if (bad < 5) {
      ADD_FAILURE() << "줄 " << line << " " << what << ": Python " << expected << " / C++ " << actual;
    }
    ++bad;
  }
}

}  // namespace

TEST(Parity, CasesFileHasAllModes) {
  const auto cases = load_cases();
  ASSERT_GE(cases.size(), 7u);
}

TEST(Parity, SameResultAsPythonReceiver) {
  const auto cases = load_cases();
  ASSERT_FALSE(cases.empty()) << "test/data/cases.csv 가 없다. python brain_cpp/test/make_golden.py";
  for (const Case& c : cases) {
    SCOPED_TRACE("case " + c.name);
    LogicConfig cfg;
    cfg.hand = c.hand == "right" ? Hand::Right : Hand::Left;
    cfg.mode = c.mode == "velocity" ? GestureMode::Velocity : GestureMode::Pitch;
    if (!c.thrust.empty()) {
      cfg.has_thrust_override = true;
      cfg.thrust_override = std::stod(c.thrust);
    }
    if (!c.pull.empty()) {
      cfg.has_pull_override = true;
      cfg.pull_override = std::stod(c.pull);
    }
    SwordLogic logic(cfg);
    const auto rec = testutil::load_recording(c.recording);
    const auto exp_lines = testutil::read_lines(testutil::data_path(c.name + ".expected.csv"));
    ASSERT_GT(exp_lines.size(), 100u);

    std::size_t e = 1;  // 기준값 줄 (0 = 머리)
    int bad = 0;
    std::uint32_t seen_events = 0;
    for (std::size_t k = 0; k < rec.recs.size(); ++k) {
      const RecordLine& r = rec.recs[k];
      const int line = rec.line_index[k];
      if (r.calibrate) {
        logic.request_calibration();
        continue;
      }
      WatchPacket pkt;
      const bool ok = parse_packet(r.text, r.len, pkt);
      // Python 이 받은 줄만 기준값에 있다 -> 받는 줄도 같아야 한다
      const bool python_took = e < exp_lines.size() && std::stoi(split(exp_lines[e], ',')[0]) == line;
      ASSERT_EQ(ok, python_took) << "줄 " << line << " 받기/버리기가 다르다: " << std::string(r.text, r.len);
      if (!ok) continue;
      const LogicOutput& o = logic.update(pkt, r.rx_s);
      const auto f = split(exp_lines[e++], ',');
      ASSERT_EQ(f.size(), 13u);
      const bool drawn = f[1] == "1", thrusting = f[2] == "1";
      if (o.drawn != drawn || o.thrusting != thrusting) {
        if (bad < 5) ADD_FAILURE() << "줄 " << line << " 발검/찌르기 상태가 다르다";
        ++bad;
      }
      near_rel(std::stod(f[3]), o.direction.x, 1e-9, "dir_x", line, bad);
      near_rel(std::stod(f[4]), o.direction.y, 1e-9, "dir_y", line, bad);
      near_rel(std::stod(f[5]), o.direction.z, 1e-9, "dir_z", line, bad);
      near_rel(std::stod(f[6]), o.target.x, 1e-9, "tgt_x", line, bad);
      near_rel(std::stod(f[7]), o.target.y, 1e-9, "tgt_y", line, bad);
      near_rel(std::stod(f[8]), o.target.z, 1e-9, "tgt_z", line, bad);
      if (f[9] == "nan") {
        EXPECT_FALSE(o.has_metric) << "줄 " << line;
      } else {
        EXPECT_TRUE(o.has_metric) << "줄 " << line;
        near_rel(std::stod(f[9]), o.metric, 1e-7, "metric", line, bad);
      }
      if (o.attitude_valid) near_rel(std::stod(f[10]), o.yaw_deg, 1e-7, "yaw_deg", line, bad);
      EXPECT_EQ(std::stoll(f[11]), o.lost) << "줄 " << line;
      const std::uint32_t ev = parse_events(f[12]);
      if (ev != o.events) {
        if (bad < 5) ADD_FAILURE() << "줄 " << line << " 사건: Python " << f[12] << " / C++ 비트 " << o.events;
        ++bad;
      }
      seen_events |= ev;
    }
    EXPECT_EQ(e, exp_lines.size()) << "기준값 줄 수가 다르다";
    EXPECT_EQ(bad, 0) << "다른 값 " << bad << " 개";
    EXPECT_NE(seen_events & kEvCalib, 0u);
  }
}

// 기준값이 판정을 실제로 다 거치는지 (시험이 '아무 일도 없는' 입력만 보는 게 아닌지)
TEST(Parity, GoldenCoversEveryGesture) {
  std::uint32_t all = 0;
  for (const auto& c : load_cases()) {
    const auto lines = testutil::read_lines(testutil::data_path(c.name + ".expected.csv"));
    for (std::size_t i = 1; i < lines.size(); ++i) {
      const auto f = split(lines[i], ',');
      if (f.size() == 13) all |= parse_events(f[12]);
    }
  }
  EXPECT_EQ(all, kEvCalib | kEvDrawButton | kEvSheathButton | kEvDrawFlick | kEvSheathPull | kEvThrust | kEvSlash);
}
