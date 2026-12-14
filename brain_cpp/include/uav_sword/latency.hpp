// 처리 시간 분포 (고정 크기 히스토그램, 1 µs 칸, 20 ms 까지). 실시간 루프에서 메모리를 잡지 않는다.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

namespace uav_sword {

class LatencyStats {
 public:
  static constexpr int kBins = 20000;  // 0 ~ 19999 µs, 그 이상은 마지막 칸

  void add(double seconds) noexcept {
    const double us = seconds * 1e6;
    int b = us <= 0.0 ? 0 : static_cast<int>(us);
    b = std::min(b, kBins - 1);
    ++hist_[static_cast<std::size_t>(b)];
    ++count_;
    max_us_ = std::max(max_us_, us);
    sum_us_ += us;
  }
  std::uint64_t count() const noexcept { return count_; }
  double max_us() const noexcept { return max_us_; }
  double mean_us() const noexcept { return count_ ? sum_us_ / static_cast<double>(count_) : 0.0; }
  // p: 0~1. 칸의 위쪽 경계 (µs)
  double percentile_us(double p) const noexcept {
    if (count_ == 0) return 0.0;
    const auto want = static_cast<std::uint64_t>(p * static_cast<double>(count_ - 1)) + 1;
    std::uint64_t acc = 0;
    for (int i = 0; i < kBins; ++i) {
      acc += hist_[static_cast<std::size_t>(i)];
      if (acc >= want) return static_cast<double>(i + 1);
    }
    return static_cast<double>(kBins);
  }
  void reset() noexcept {
    hist_.fill(0);
    count_ = 0;
    max_us_ = sum_us_ = 0.0;
  }

 private:
  std::array<std::uint32_t, kBins> hist_{};
  std::uint64_t count_ = 0;
  double max_us_ = 0.0;
  double sum_us_ = 0.0;
};

}  // namespace uav_sword
