// sword_brain: 워치 UDP(약 100 Hz)를 받아 드론 위치 명령을 낸다. 2단계 'C++ 두뇌' 실행 프로그램.
//
//   sword_brain                              # 모의 드론 (기본, 드론 없이)
//   sword_brain --backend log --log cmds.csv  # 명령을 CSV 로만
//   sword_brain --record session.rec          # 받은 패킷을 녹화 (나중에 sword_replay 로 다시 돌림)
//   sword_brain --backend crazyflie --uri radio://0/80/2M/E7E7E7E7E7 --arena 1.0,0.0,0.0,0
//
// 루프 (스레드 하나):
//   select 로 '패킷이 오거나 다음 감시 시각'까지 기다린다
//   -> 와 있는 패킷을 모두 꺼내 바로 처리하고 바로 보낸다 (패킷 -> 명령 지연을 짧게)
//   -> 감시 시각이 되면 on_tick (입력이 끊겼으면 제자리 / 착륙 / 정지 명령)
// 루프 안에서는 메모리를 새로 잡지 않는다. 화면 출력은 0.5 s 에 한 줄.
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include "options.hpp"
#include "udp.hpp"
#include "uav_sword/brain.hpp"
#include "uav_sword/latency.hpp"
#include "uav_sword/recording.hpp"
#include "uav_sword/sinks.hpp"

#ifdef BRAIN_HAVE_CRAZYFLIE
#include "crazyflie_sink.hpp"
#endif

using namespace uav_sword;

namespace {

std::atomic<bool> g_stop{false};
std::atomic<bool> g_calibrate{false};

void on_signal(int) { g_stop.store(true); }

void usage() {
  std::printf(
      "사용: sword_brain [옵션]\n"
      "  --port N             워치 UDP 포트 (기본 5005)\n"
      "  --backend sim|log|crazyflie   명령을 보낼 곳 (기본 sim)\n"
      "  --log FILE           명령을 CSV 로도 기록\n"
      "  --record FILE        받은 패킷을 녹화 (.rec)\n"
      "  --uri URI            crazyflie 주소 (기본 radio://0/80/2M/E7E7E7E7E7)\n"
      "  --arena x,y,z,yaw    사용자가 선 곳과 바라보는 방향 (비행장 좌표, m·도)\n"
      "  --tick-hz HZ         끊김 감시 주기 (기본 100)\n"
      "  --duration S         S 초 뒤 끝냄 (0 = Ctrl+C 까지)\n"
      "  --quiet              상태 줄을 찍지 않음\n"
      "%s"
      "실행 중 Enter = 지금 손 방향을 정면으로 (착륙·정지 후 다시 무장도 이것으로)\n"
      "UDP 로 'CALIBRATE' 를 보내도 같다.\n",
      cli::common_help());
}

double now_s() {
  using clock = std::chrono::steady_clock;
  static const auto t0 = clock::now();
  return std::chrono::duration<double>(clock::now() - t0).count();
}

}  // namespace

int main(int argc, char** argv) {
  BrainConfig cfg;
  int port = 5005;
  std::string backend = "sim", log_path, record_path, uri = "radio://0/80/2M/E7E7E7E7E7";
  ArenaFrame arena;
  double tick_hz = 100.0, duration = 0.0;
  bool quiet = false;
  for (int i = 1; i < argc; ++i) {
    std::string err;
    const char* a = argv[i];
    const bool has_v = i + 1 < argc;
    if (cli::parse_common(argc, argv, i, cfg, err)) {
      if (!err.empty()) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 2;
      }
    } else if (!std::strcmp(a, "--port") && has_v) {
      port = std::atoi(argv[++i]);
    } else if (!std::strcmp(a, "--backend") && has_v) {
      backend = argv[++i];
    } else if (!std::strcmp(a, "--log") && has_v) {
      log_path = argv[++i];
    } else if (!std::strcmp(a, "--record") && has_v) {
      record_path = argv[++i];
    } else if (!std::strcmp(a, "--uri") && has_v) {
      uri = argv[++i];
    } else if (!std::strcmp(a, "--arena") && has_v) {
      if (std::sscanf(argv[++i], "%lf,%lf,%lf,%lf", &arena.origin.x, &arena.origin.y, &arena.origin.z,
                      &arena.yaw_deg) != 4) {
        std::fprintf(stderr, "--arena: x,y,z,yaw 형식이어야 한다\n");
        return 2;
      }
    } else if (!std::strcmp(a, "--tick-hz") && has_v) {
      tick_hz = std::atof(argv[++i]);
    } else if (!std::strcmp(a, "--duration") && has_v) {
      duration = std::atof(argv[++i]);
    } else if (!std::strcmp(a, "--quiet")) {
      quiet = true;
    } else if (!std::strcmp(a, "-h") || !std::strcmp(a, "--help")) {
      usage();
      return 0;
    } else {
      std::fprintf(stderr, "모르는 옵션: %s\n", a);
      usage();
      return 2;
    }
  }
  if (port <= 0 || port > 65535 || !(tick_hz > 0.0)) {
    usage();
    return 2;
  }

  // ---- 출력 준비 (루프 밖에서 모두 만든다)
  SimDrone sim(cfg.safety);
  std::FILE* log_file = nullptr;
  if (!log_path.empty()) {
    log_file = std::fopen(log_path.c_str(), "wb");
    if (!log_file) {
      std::fprintf(stderr, "쓸 수 없다: %s\n", log_path.c_str());
      return 2;
    }
  } else if (backend == "log") {
    log_file = stdout;
    quiet = true;
  }
  auto csv = std::make_unique<CsvSink>(log_file);
  std::unique_ptr<CommandSink> drone;
  FanoutSink sink;
  if (backend == "sim") {
    sink.add(&sim);
  } else if (backend == "log") {
    // csv 만
  } else if (backend == "crazyflie") {
#ifdef BRAIN_HAVE_CRAZYFLIE
    try {
      drone = std::make_unique<CrazyflieSink>(uri, arena);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "Crazyflie 연결 실패 (%s): %s\n", uri.c_str(), e.what());
      return 1;
    }
    sink.add(drone.get());
    sink.add(&sim);  // 같은 명령을 모의 드론에도 넣어 통계를 본다
#else
    std::fprintf(stderr, "이 빌드에는 Crazyflie 백엔드가 없다. cmake -DBRAIN_WITH_CRAZYFLIE=ON 으로 다시 빌드할 것\n");
    return 2;
#endif
  } else {
    std::fprintf(stderr, "--backend: sim, log, crazyflie 중 하나: %s\n", backend.c_str());
    return 2;
  }
  if (log_file) sink.add(csv.get());

  std::FILE* rec_file = nullptr;
  if (!record_path.empty()) {
    rec_file = std::fopen(record_path.c_str(), "wb");
    if (!rec_file) {
      std::fprintf(stderr, "쓸 수 없다: %s\n", record_path.c_str());
      return 2;
    }
  }
  auto recorder = std::make_unique<RecordWriter>(rec_file);

  UdpReceiver udp;
  std::string err;
  if (!udp.open(static_cast<std::uint16_t>(port), err)) {
    std::fprintf(stderr, "UDP %d: %s\n", port, err.c_str());
    return 1;
  }
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  // Enter = 정면 보정 (입력은 따로 도는 스레드가 읽고 깃발만 세운다)
  std::thread([] {
    char line[64];
    while (std::fgets(line, sizeof line, stdin)) g_calibrate.store(true);
  }).detach();

  auto brain = std::make_unique<Brain>(cfg);
  auto lat = std::make_unique<LatencyStats>();
  std::fprintf(stderr, "UDP %d 수신 대기 (백엔드 %s, 판정 %s, 자세 %s, 거르기 %s)\n", port, backend.c_str(),
               cfg.logic.mode == GestureMode::Pitch ? "pitch" : "velocity",
               cfg.attitude.mode == AttitudeMode::Watch ? "watch" : "fused",
               cfg.smoothing == Smoothing::OneEuro ? "oneeuro" : "lerp");

  using clock = std::chrono::steady_clock;
  const double period = 1.0 / tick_hz;
  const double t_start = now_s();
  double next_tick = t_start + period;
  double next_print = t_start + 0.5;
  unsigned long long packets = 0, bad = 0, packets_at_print = 0;
  char buf[512];

  while (!g_stop.load()) {
    double t = now_s();
    if (duration > 0.0 && t - t_start >= duration) break;
    if (udp.wait(next_tick - t) < 0) {
      std::fprintf(stderr, "UDP 오류\n");
      break;
    }
    // 와 있는 패킷을 모두 처리
    for (;;) {
      const int n = udp.recv(buf, static_cast<int>(sizeof buf) - 1);
      if (n <= 0) break;
      const auto t0 = clock::now();
      const double rx = now_s();
      if (n == 9 && std::memcmp(buf, "CALIBRATE", 9) == 0) {
        g_calibrate.store(true);
        continue;
      }
      recorder->packet(rx, buf, static_cast<std::size_t>(n));
      WatchPacket pkt;
      if (!parse_packet(buf, static_cast<std::size_t>(n), pkt)) {
        ++bad;
        continue;
      }
      ++packets;
      if (brain->on_packet(pkt, rx)) sink.send(brain->command());
      lat->add(std::chrono::duration<double>(clock::now() - t0).count());
    }
    if (g_calibrate.exchange(false)) {
      brain->request_calibration();
      recorder->calibrate(now_s());
      std::fprintf(stderr, ">> 다음 패킷에서 정면 보정\n");
    }
    t = now_s();
    if (t >= next_tick) {
      if (brain->on_tick(t)) sink.send(brain->command());
      next_tick += period;
      if (next_tick < t) next_tick = t + period;  // 오래 멈췄으면 밀린 감시는 건너뜀
    }
    if (!quiet && t >= next_print) {
      const Command& c = brain->command();
      const double rate = static_cast<double>(packets - packets_at_print) / (t - next_print + 0.5);
      packets_at_print = packets;
      next_print = t + 0.5;
      std::printf("[%5.1f Hz 손실 %lld] %-5s %s  목표 (%5.2f, %5.2f, %5.2f) yaw %6.1f  처리 p99 %.0f µs\n", rate,
                  static_cast<long long>(brain->logic().lost), to_string(c.mode), c.drawn ? "발검" : "회수", c.pos.x,
                  c.pos.y, c.pos.z, c.yaw_deg, lat->percentile_us(0.99));
      std::fflush(stdout);
    }
  }

  // 끝낼 때: 드론이 떠 있으면 정지 명령 (Crazyflie 백엔드는 소멸자에서도 한 번 더 보낸다)
  Command stop = brain->command();
  stop.mode = FlightMode::Stop;
  stop.t = now_s();
  sink.send(stop);
  if (rec_file) std::fclose(rec_file);
  if (log_file && log_file != stdout) std::fclose(log_file);

  std::printf("패킷 %llu 개, 형식 오류 %llu 개\n", packets, bad);
  std::printf("패킷 처리 시간: 평균 %.1f µs, p50 %.0f µs, p99 %.0f µs, 최대 %.1f µs\n", lat->mean_us(),
              lat->percentile_us(0.5), lat->percentile_us(0.99), lat->max_us());
  if (backend != "log") cli::print_sim_stats(sim.stats(), cfg.safety);
  return 0;
}
