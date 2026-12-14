// sword_replay: 녹화(.rec)를 두뇌에 흘려 넣고 모의 드론으로 돌려 본다. 워치도 드론도 필요 없다.
//
//   sword_replay test/data/igeo2_clean.rec
//   sword_replay my_session.rec --out cmds.csv --attitude fused
//   sword_replay x.rec --check          # 울타리·속도·몸 둘레를 어기거나 마지막에 착륙·정지하지 않으면 실패 (CI)
//
// 시간은 녹화된 수신 시각을 따른다. 패킷 사이에는 --tick-hz 간격으로 끊김 감시(on_tick)를 돌리고,
// 녹화가 끝난 뒤에는 드론이 정지할 때까지(최대 --tail 초) 감시를 더 돌려 '입력이 끊기면 내려앉는지'까지 본다.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "options.hpp"
#include "uav_sword/brain.hpp"
#include "uav_sword/latency.hpp"
#include "uav_sword/recording.hpp"
#include "uav_sword/sinks.hpp"

using namespace uav_sword;

namespace {
void usage() {
  std::printf(
      "사용: sword_replay <녹화.rec> [옵션]\n"
      "  --out FILE        두뇌가 낸 명령을 CSV 로\n"
      "  --tick-hz HZ      끊김 감시 주기 (기본 100)\n"
      "  --tail S          녹화가 끝난 뒤 정지를 기다릴 최대 시간 (기본 30 s)\n"
      "  --check           안전 조건을 어기면 종료 코드 1\n"
      "%s",
      cli::common_help());
}
}  // namespace

int main(int argc, char** argv) {
  BrainConfig cfg;
  const char* path = nullptr;
  const char* out_path = nullptr;
  double tick_hz = 100.0, tail = 30.0;
  bool check = false;
  for (int i = 1; i < argc; ++i) {
    std::string err;
    if (cli::parse_common(argc, argv, i, cfg, err)) {
      if (!err.empty()) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 2;
      }
    } else if (!std::strcmp(argv[i], "--out") && i + 1 < argc) {
      out_path = argv[++i];
    } else if (!std::strcmp(argv[i], "--tick-hz") && i + 1 < argc) {
      tick_hz = std::atof(argv[++i]);
    } else if (!std::strcmp(argv[i], "--tail") && i + 1 < argc) {
      tail = std::atof(argv[++i]);
    } else if (!std::strcmp(argv[i], "--check")) {
      check = true;
    } else if (!std::strcmp(argv[i], "-h") || !std::strcmp(argv[i], "--help")) {
      usage();
      return 0;
    } else if (argv[i][0] != '-' && !path) {
      path = argv[i];
    } else {
      std::fprintf(stderr, "모르는 옵션: %s\n", argv[i]);
      usage();
      return 2;
    }
  }
  if (!path || !(tick_hz > 0.0)) {
    usage();
    return 2;
  }

  // 녹화는 루프 전에 다 읽어 둔다 (재생 중 디스크·메모리 잡기 없음)
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    std::fprintf(stderr, "열 수 없다: %s\n", path);
    return 2;
  }
  std::vector<std::string> lines;
  for (std::string l; std::getline(in, l);) lines.push_back(l);
  std::vector<RecordLine> recs;
  recs.reserve(lines.size());
  for (const auto& l : lines) {
    RecordLine r;
    if (parse_record_line(l.data(), l.size(), r)) recs.push_back(r);
  }
  if (recs.empty()) {
    std::fprintf(stderr, "녹화에 사건이 없다: %s\n", path);
    return 2;
  }

  std::FILE* out = out_path ? std::fopen(out_path, "wb") : nullptr;
  if (out_path && !out) {
    std::fprintf(stderr, "쓸 수 없다: %s\n", out_path);
    return 2;
  }
  CsvSink csv(out);
  SimDrone sim(cfg.safety);
  FanoutSink sink;
  sink.add(&sim);
  if (out) sink.add(&csv);

  Brain brain(cfg);
  LatencyStats lat;
  const double period = 1.0 / tick_hz;
  double next_tick = recs.front().rx_s;
  std::size_t packets = 0, rejected = 0;
  using clock = std::chrono::steady_clock;

  auto run_ticks_until = [&](double t) {
    while (next_tick < t) {
      if (brain.on_tick(next_tick)) sink.send(brain.command());
      next_tick += period;
    }
  };

  for (const RecordLine& r : recs) {
    run_ticks_until(r.rx_s);
    if (r.calibrate) {
      brain.request_calibration();
      continue;
    }
    const auto t0 = clock::now();
    WatchPacket pkt;
    if (!parse_packet(r.text, r.len, pkt)) {
      ++rejected;
      continue;
    }
    const bool send = brain.on_packet(pkt, r.rx_s);
    if (send) sink.send(brain.command());
    lat.add(std::chrono::duration<double>(clock::now() - t0).count());
    ++packets;
  }
  // 입력이 끊긴 뒤: 정지할 때까지 (최대 tail 초)
  const double t_last = recs.back().rx_s;
  while (brain.mode() != FlightMode::Stop && brain.mode() != FlightMode::Idle && next_tick < t_last + tail) {
    run_ticks_until(next_tick + period * 0.5);
  }
  const bool stopped = brain.mode() == FlightMode::Stop;
  if (out) std::fclose(out);

  std::printf("녹화 %s: 패킷 %zu 개 처리, %zu 개 버림 (형식 오류)\n", path, packets, rejected);
  std::printf("패킷 처리 시간 (해석+두뇌+출력): 평균 %.1f µs, p50 %.0f µs, p99 %.0f µs, 최대 %.1f µs\n",
              lat.mean_us(), lat.percentile_us(0.5), lat.percentile_us(0.99), lat.max_us());
  if (stopped) std::printf("마지막 패킷 뒤 %.2f s 만에 착륙·정지\n", next_tick - t_last);
  std::printf("마지막 상태: %s, 모의 드론 (%.2f, %.2f, %.2f) 모터 %s\n", to_string(brain.mode()), sim.position().x,
              sim.position().y, sim.position().z, sim.motors_on() ? "켜짐" : "꺼짐");
  cli::print_sim_stats(sim.stats(), cfg.safety);

  if (check) {
    const SimStats& s = sim.stats();
    bool ok = true;
    auto fail = [&](const char* why) {
      std::printf("실패: %s\n", why);
      ok = false;
    };
    if (s.sent[static_cast<int>(FlightMode::Track)] == 0) fail("한 번도 손을 따라가지 않았다");
    if (s.fence_violations) fail("울타리 밖 명령이 있다");
    if (s.max_cmd_speed > cfg.safety.v_max * 1.001 + 1e-9) fail("최대 속도를 넘었다");
    if (s.max_cmd_vz > cfg.safety.vz_max * 1.001 + 1e-9 && s.max_cmd_vz > cfg.safety.land_speed * 1.001)
      fail("위아래 최대 속도를 넘었다");
    if (s.sent[1] && s.min_user_dist < cfg.safety.keepout_radius - 1e-6) fail("사용자 몸 둘레 금지 구역에 들어갔다");
    if (!stopped) fail("입력이 끊긴 뒤 착륙·정지하지 않았다");
    std::printf("%s\n", ok ? "확인: 안전 조건을 모두 지켰다" : "확인 실패");
    return ok ? 0 : 1;
  }
  return 0;
}
