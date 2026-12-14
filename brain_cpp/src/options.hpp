// sword_brain / sword_replay 가 함께 쓰는 명령행 옵션 (판정·필터·울타리).
#pragma once

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "uav_sword/brain.hpp"
#include "uav_sword/sinks.hpp"

namespace uav_sword::cli {

inline bool parse_vec3(const char* s, Vec3& v) {
  return std::sscanf(s, "%lf,%lf,%lf", &v.x, &v.y, &v.z) == 3;
}

inline const char* common_help() {
  return "  --hand left|right          워치를 찬 손 (기본 left)\n"
         "  --mode pitch|velocity      손동작 판정 방식 (기본 pitch, 1단계와 같음)\n"
         "  --thrust X / --pull X      판정 기준 바꾸기 (1단계 --thrust/--pull 과 같음)\n"
         "  --attitude watch|fused     자세: 워치 값 그대로(기본) / 자이로와 섞는 상보 필터\n"
         "  --attitude-tau S           상보 필터 시간상수 (기본 0.3 s)\n"
         "  --smoothing oneeuro|lerp   손떨림 거르기 (기본 oneeuro, lerp = 1단계와 같음)\n"
         "  --min-cutoff HZ --beta B   One-Euro 값 (기본 1.5 Hz, 1.5)\n"
         "  --fence-min x,y,z --fence-max x,y,z   울타리 (기본 -3,-3,0.3 / 3.5,3,2.5 m)\n"
         "  --keepout R                사용자 몸 둘레 금지 반지름 (기본 0.5 m)\n"
         "  --vmax V --vzmax V         최대 속도 (기본 2.0 / 1.0 m/s)\n"
         "  --hold-after S --land-after S   입력이 끊기면 제자리 / 착륙 (기본 0.25 / 2.0 s)\n"
         "  --start x,y,z              드론 출발 위치 (사용자 좌표, 기본 0.3,-0.5,0)\n";
}

// argv[i] 가 공통 옵션이면 읽고 i 를 옮긴 뒤 true. 값이 틀리면 err 에 적고 true.
inline bool parse_common(int argc, char** argv, int& i, BrainConfig& c, std::string& err) {
  const char* a = argv[i];
  auto need = [&](const char* name) -> const char* {
    if (i + 1 >= argc) {
      err = std::string(name) + " 뒤에 값이 필요하다";
      return nullptr;
    }
    return argv[++i];
  };
  auto num = [&](const char* name, double& out) {
    const char* v = need(name);
    if (!v) return;
    char* end = nullptr;
    out = std::strtod(v, &end);
    if (end == v || *end != '\0') err = std::string(name) + ": 숫자가 아니다: " + v;
  };
  auto vec = [&](const char* name, Vec3& out) {
    const char* v = need(name);
    if (v && !parse_vec3(v, out)) err = std::string(name) + ": x,y,z 형식이어야 한다: " + v;
  };
  if (!std::strcmp(a, "--hand")) {
    const char* v = need(a);
    if (!v) return true;
    if (!std::strcmp(v, "left")) c.logic.hand = Hand::Left;
    else if (!std::strcmp(v, "right")) c.logic.hand = Hand::Right;
    else err = std::string("--hand: left 또는 right: ") + v;
  } else if (!std::strcmp(a, "--mode")) {
    const char* v = need(a);
    if (!v) return true;
    if (!std::strcmp(v, "pitch")) c.logic.mode = GestureMode::Pitch;
    else if (!std::strcmp(v, "velocity")) c.logic.mode = GestureMode::Velocity;
    else err = std::string("--mode: pitch 또는 velocity: ") + v;
  } else if (!std::strcmp(a, "--thrust")) {
    num(a, c.logic.thrust_override);
    c.logic.has_thrust_override = true;
  } else if (!std::strcmp(a, "--pull")) {
    num(a, c.logic.pull_override);
    c.logic.has_pull_override = true;
  } else if (!std::strcmp(a, "--attitude")) {
    const char* v = need(a);
    if (!v) return true;
    if (!std::strcmp(v, "watch")) c.attitude.mode = AttitudeMode::Watch;
    else if (!std::strcmp(v, "fused")) c.attitude.mode = AttitudeMode::Fused;
    else err = std::string("--attitude: watch 또는 fused: ") + v;
  } else if (!std::strcmp(a, "--attitude-tau")) {
    num(a, c.attitude.tau);
  } else if (!std::strcmp(a, "--smoothing")) {
    const char* v = need(a);
    if (!v) return true;
    if (!std::strcmp(v, "oneeuro")) c.smoothing = Smoothing::OneEuro;
    else if (!std::strcmp(v, "lerp")) c.smoothing = Smoothing::Lerp;
    else err = std::string("--smoothing: oneeuro 또는 lerp: ") + v;
  } else if (!std::strcmp(a, "--min-cutoff")) {
    num(a, c.one_euro.min_cutoff);
  } else if (!std::strcmp(a, "--beta")) {
    num(a, c.one_euro.beta);
  } else if (!std::strcmp(a, "--fence-min")) {
    vec(a, c.safety.fence_min);
  } else if (!std::strcmp(a, "--fence-max")) {
    vec(a, c.safety.fence_max);
  } else if (!std::strcmp(a, "--keepout")) {
    num(a, c.safety.keepout_radius);
  } else if (!std::strcmp(a, "--vmax")) {
    num(a, c.safety.v_max);
  } else if (!std::strcmp(a, "--vzmax")) {
    num(a, c.safety.vz_max);
  } else if (!std::strcmp(a, "--hold-after")) {
    num(a, c.safety.hold_after);
  } else if (!std::strcmp(a, "--land-after")) {
    num(a, c.safety.land_after);
  } else if (!std::strcmp(a, "--start")) {
    vec(a, c.safety.start_pos);
  } else {
    return false;
  }
  return true;
}

inline void print_sim_stats(const SimStats& s, const SafetyConfig& c) {
  std::printf("모의 드론: 명령 track %llu / hold %llu / land %llu / stop %llu\n",
              static_cast<unsigned long long>(s.sent[1]), static_cast<unsigned long long>(s.sent[2]),
              static_cast<unsigned long long>(s.sent[3]), static_cast<unsigned long long>(s.sent[4]));
  std::printf("  명령 최대 속도 %.2f m/s (한계 %.2f), 위아래 %.2f m/s (한계 %.2f)\n", s.max_cmd_speed, c.v_max,
              s.max_cmd_vz, c.vz_max);
  std::printf("  사용자 축과 최소 거리 %.2f m (한계 %.2f), 울타리 밖 명령 %llu 번\n",
              s.min_user_dist > 1e8 ? 0.0 : s.min_user_dist, c.keepout_radius,
              static_cast<unsigned long long>(s.fence_violations));
  std::printf("  명령과 모의 드론 최대 차이 %.2f m, 날아간 거리 %.1f m\n", s.max_track_err, s.path_len);
}

}  // namespace uav_sword::cli
