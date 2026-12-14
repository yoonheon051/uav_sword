#include "uav_sword/packet.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

namespace uav_sword {

namespace {

bool is_space(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f'; }

// [b, e) 를 double 로. Python float() 처럼 앞뒤 공백은 허용하고 그 밖의 찌꺼기는 실패.
bool parse_double(const char* b, const char* e, double& out) {
  while (b < e && is_space(*b)) ++b;
  while (e > b && is_space(e[-1])) --e;
  const std::size_t n = static_cast<std::size_t>(e - b);
  if (n == 0 || n >= 64) return false;
  char buf[64];
  std::memcpy(buf, b, n);
  buf[n] = '\0';
  char* end = nullptr;
  const double v = std::strtod(buf, &end);
  if (end != buf + n) return false;
  if (!std::isfinite(v)) return false;
  out = v;
  return true;
}

}  // namespace

bool parse_packet(const char* text, std::size_t len, WatchPacket& out) noexcept {
  // Python text.strip()
  const char* b = text;
  const char* e = text + len;
  while (b < e && is_space(*b)) ++b;
  while (e > b && is_space(e[-1])) --e;

  // 칸 나누기 (최대 17칸)
  constexpr int kMax = 17;
  const char* fb[kMax + 1];
  const char* fe[kMax + 1];
  int nf = 0;
  const char* p = b;
  for (;;) {
    const char* c = p;
    while (c < e && *c != ',') ++c;
    if (nf > kMax) return false;
    fb[nf] = p;
    fe[nf] = c;
    ++nf;
    if (c >= e) break;
    p = c + 1;
  }
  if (nf > kMax) return false;

  const std::size_t head_len = static_cast<std::size_t>(fe[0] - fb[0]);
  const bool igeo1 = head_len == 5 && std::memcmp(fb[0], "IGEO1", 5) == 0 && nf == 14;
  const bool igeo2 = head_len == 5 && std::memcmp(fb[0], "IGEO2", 5) == 0 && nf == 17;
  if (!igeo1 && !igeo2) return false;

  double f[16];
  for (int i = 1; i < nf; ++i) {
    if (!parse_double(fb[i], fe[i], f[i - 1])) return false;
  }
  // Python int(float) 는 0 쪽으로 자른다. 너무 큰 값은 받지 않는다.
  for (int i : {0, 1, 12}) {
    if (std::fabs(f[i]) > 9.0e15) return false;
  }
  WatchPacket pk;
  pk.seq = static_cast<std::int64_t>(f[0]);
  pk.t_ms = static_cast<std::int64_t>(f[1]);
  pk.q = {f[2], f[3], f[4], f[5]};
  pk.gyro = {f[6], f[7], f[8]};
  pk.lin = {f[9], f[10], f[11]};
  pk.drawn = static_cast<std::int64_t>(f[12]) != 0;
  pk.has_raw = igeo2;
  if (igeo2) pk.raw = {f[13], f[14], f[15]};
  out = pk;
  return true;
}

}  // namespace uav_sword
