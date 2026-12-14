// 실시간 경로(패킷 해석 -> 두뇌 -> 모의 드론 출력)가 메모리를 새로 잡지 않는지.
// 전역 operator new 를 바꿔 '세는 중'일 때 몇 번 불렸는지 센다.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <new>

#include "test_util.hpp"
#include "uav_sword/brain.hpp"
#include "uav_sword/latency.hpp"
#include "uav_sword/sinks.hpp"

namespace {
std::atomic<bool> g_counting{false};
std::atomic<long> g_allocs{0};
}  // namespace

void* operator new(std::size_t n) {
  if (g_counting.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (n == 0) n = 1;
  if (void* p = std::malloc(n)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace uav_sword;

namespace {
void run(const char* recname, AttitudeMode att, Smoothing sm, long& allocs, LatencyStats& lat) {
  const auto rec = testutil::load_recording(recname);
  BrainConfig cfg;
  cfg.attitude.mode = att;
  cfg.smoothing = sm;
  auto brain = std::make_unique<Brain>(cfg);
  auto sim = std::make_unique<SimDrone>(cfg.safety);
  std::FILE* devnull = std::tmpfile();
  auto csv = std::make_unique<CsvSink>(devnull);
  FanoutSink sink;
  sink.add(sim.get());
  sink.add(csv.get());

  using clock = std::chrono::steady_clock;
  double next_tick = rec.recs.front().rx_s;
  g_allocs = 0;
  g_counting = true;
  for (const auto& r : rec.recs) {
    while (next_tick < r.rx_s) {
      if (brain->on_tick(next_tick)) sink.send(brain->command());
      next_tick += 0.01;
    }
    if (r.calibrate) {
      brain->request_calibration();
      continue;
    }
    const auto t0 = clock::now();
    WatchPacket p;
    if (!parse_packet(r.text, r.len, p)) continue;
    if (brain->on_packet(p, r.rx_s)) sink.send(brain->command());
    lat.add(std::chrono::duration<double>(clock::now() - t0).count());
  }
  for (int k = 0; k < 500; ++k) {
    if (brain->on_tick(next_tick)) sink.send(brain->command());
    next_tick += 0.01;
  }
  g_counting = false;
  allocs = g_allocs.load();
  if (devnull) std::fclose(devnull);
}
}  // namespace

TEST(Realtime, NoHeapAllocationInLoop) {
  for (const char* recname : {"igeo2_clean.rec", "igeo1_clean.rec", "igeo2_rough.rec"}) {
    for (auto att : {AttitudeMode::Watch, AttitudeMode::Fused}) {
      for (auto sm : {Smoothing::OneEuro, Smoothing::Lerp}) {
        long allocs = -1;
        auto lat = std::make_unique<LatencyStats>();
        run(recname, att, sm, allocs, *lat);
        EXPECT_EQ(allocs, 0) << recname;
        std::printf("%-18s %-6s %-8s 처리 시간 평균 %.2f µs, p99 %.0f µs, 최대 %.1f µs (%llu 패킷)\n", recname,
                    att == AttitudeMode::Fused ? "fused" : "watch", sm == Smoothing::Lerp ? "lerp" : "oneeuro",
                    lat->mean_us(), lat->percentile_us(0.99), lat->max_us(),
                    static_cast<unsigned long long>(lat->count()));
      }
    }
  }
}

TEST(Realtime, CounterActuallyCounts) {
  // 세는 장치가 제대로 동작하는지 (이게 0 이면 위 시험은 의미가 없다)
  // clang 은 바로 지우는 new/delete 짝을 통째로 없앨 수 있다 (표준이 허용) -> 포인터를 volatile 전역으로 내보낸다
  static int* volatile escaped = nullptr;
  g_allocs = 0;
  g_counting = true;
  escaped = new int(3);
  g_counting = false;
  delete escaped;
  EXPECT_EQ(g_allocs.load(), 1);
}
