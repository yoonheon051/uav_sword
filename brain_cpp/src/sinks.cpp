#include "uav_sword/sinks.hpp"

#include <algorithm>
#include <cmath>

namespace uav_sword {

SimDrone::SimDrone(const SafetyConfig& fence, double tau) noexcept
    : fence_(fence), tau_(tau), pos_(fence.start_pos), last_cmd_(fence.start_pos) {}

void SimDrone::send(const Command& cmd) noexcept {
  const int mi = static_cast<int>(cmd.mode);
  if (mi >= 0 && mi < 5) ++stats_.sent[mi];
  const double dt = has_last_ ? std::min(std::max(cmd.t - last_t_, 0.0), 0.1) : 0.0;

  if (cmd.mode == FlightMode::Idle) return;
  if (cmd.mode == FlightMode::Stop) {
    motors_ = false;
    pos_.z = 0.0;  // 모터를 끄면 떨어진다 (착륙 높이가 낮을 때만 정지하므로 거의 그 자리)
    has_last_ = true;
    last_t_ = cmd.t;
    last_cmd_ = cmd.pos;
    return;
  }
  motors_ = true;

  if (has_last_ && dt > 0.0) {
    const Vec3 dv = cmd.pos - last_cmd_;
    stats_.max_cmd_speed = std::max(stats_.max_cmd_speed, norm(dv) / dt);
    stats_.max_cmd_vz = std::max(stats_.max_cmd_vz, std::fabs(dv.z) / dt);
    // 1차 지연으로 명령을 따라감
    const double a = 1.0 - std::exp(-dt / tau_);
    const Vec3 next = lerp(pos_, cmd.pos, a);
    stats_.path_len += norm(next - pos_);
    pos_ = next;
  }
  has_last_ = true;
  last_t_ = cmd.t;
  last_cmd_ = cmd.pos;

  const Vec3& p = cmd.pos;
  const bool climbing_or_landing = cmd.mode == FlightMode::Land || p.z < fence_.fence_min.z;
  const bool z_ok = climbing_or_landing ? p.z <= fence_.fence_max.z : (p.z >= fence_.fence_min.z - 1e-9 && p.z <= fence_.fence_max.z + 1e-9);
  if (p.x < fence_.fence_min.x - 1e-9 || p.x > fence_.fence_max.x + 1e-9 || p.y < fence_.fence_min.y - 1e-9 ||
      p.y > fence_.fence_max.y + 1e-9 || !z_ok) {
    ++stats_.fence_violations;
  }
  if (p.z > 0.05) stats_.min_user_dist = std::min(stats_.min_user_dist, std::hypot(p.x, p.y));
  stats_.max_track_err = std::max(stats_.max_track_err, norm(cmd.pos - pos_));
}

CsvSink::CsvSink(std::FILE* file) noexcept : file_(file) {
  if (file_) {
    std::setvbuf(file_, buf_.data(), _IOFBF, buf_.size());
    std::fputs(header(), file_);
    std::fputc('\n', file_);
  }
}

const char* CsvSink::header() noexcept {
  return "t,mode,x,y,z,yaw_deg,desired_x,desired_y,desired_z,drawn,thrusting,events,flags";
}

void CsvSink::send(const Command& c) noexcept {
  if (!file_) return;
  char line[256];
  const int n = std::snprintf(line, sizeof line, "%.4f,%s,%.4f,%.4f,%.4f,%.2f,%.4f,%.4f,%.4f,%d,%d,%u,%u\n", c.t,
                              to_string(c.mode), c.pos.x, c.pos.y, c.pos.z, c.yaw_deg, c.desired.x, c.desired.y,
                              c.desired.z, c.drawn ? 1 : 0, c.thrusting ? 1 : 0, static_cast<unsigned>(c.events),
                              static_cast<unsigned>(c.flags));
  if (n > 0) std::fwrite(line, 1, static_cast<std::size_t>(std::min<int>(n, sizeof line - 1)), file_);
}

}  // namespace uav_sword
