// 녹화 형식: 한 줄 = 한 사건.
//   <수신 시각 ms>;<워치 패킷 CSV 그대로>
//   <수신 시각 ms>;CALIBRATE          정면 보정 요청
// sword_brain --record 가 쓰고, sword_replay 와 gtest 가 읽는다. test/make_golden.py 도 같은 형식을 쓴다.
#pragma once

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace uav_sword {

struct RecordLine {
  double rx_s = 0.0;
  bool calibrate = false;
  const char* text = nullptr;  // 패킷 글자 (line 안을 가리킴)
  std::size_t len = 0;
};

inline bool parse_record_line(const char* line, std::size_t len, RecordLine& out) noexcept {
  const char* semi = static_cast<const char*>(std::memchr(line, ';', len));
  if (!semi || semi == line) return false;
  const std::size_t n = static_cast<std::size_t>(semi - line);
  if (n >= 40) return false;
  char buf[40];
  std::memcpy(buf, line, n);
  buf[n] = '\0';
  char* end = nullptr;
  const double ms = std::strtod(buf, &end);
  if (end != buf + n) return false;
  out.rx_s = ms / 1000.0;
  out.text = semi + 1;
  out.len = len - n - 1;
  while (out.len > 0 && (out.text[out.len - 1] == '\n' || out.text[out.len - 1] == '\r')) --out.len;
  out.calibrate = out.len == 9 && std::memcmp(out.text, "CALIBRATE", 9) == 0;
  return true;
}

// 녹화 쓰기. 파일 버퍼(64 KiB)는 처음에 한 번 잡는다.
class RecordWriter {
 public:
  explicit RecordWriter(std::FILE* f) noexcept : f_(f) {
    if (f_) std::setvbuf(f_, buf_, _IOFBF, sizeof buf_);
  }
  void packet(double rx_s, const char* text, std::size_t len) noexcept {
    if (!f_) return;
    while (len > 0 && (text[len - 1] == '\n' || text[len - 1] == '\r')) --len;
    std::fprintf(f_, "%.3f;", rx_s * 1000.0);
    std::fwrite(text, 1, len, f_);
    std::fputc('\n', f_);
  }
  void calibrate(double rx_s) noexcept {
    if (f_) std::fprintf(f_, "%.3f;CALIBRATE\n", rx_s * 1000.0);
  }

 private:
  std::FILE* f_;
  char buf_[1 << 16];
};

}  // namespace uav_sword
