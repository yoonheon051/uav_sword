// 시험용: test/data 의 녹화·기준값 읽기
#pragma once

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "uav_sword/recording.hpp"

namespace testutil {

inline std::string data_path(const std::string& name) { return std::string(BRAIN_TEST_DATA) + "/" + name; }

inline std::vector<std::string> read_lines(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::vector<std::string> out;
  for (std::string l; std::getline(in, l);) {
    if (!l.empty() && l.back() == '\r') l.pop_back();
    out.push_back(l);
  }
  return out;
}

inline std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  std::string cur;
  std::istringstream is(s);
  while (std::getline(is, cur, sep)) out.push_back(cur);
  if (!s.empty() && s.back() == sep) out.emplace_back();
  return out;
}

struct Recording {
  std::vector<std::string> lines;  // 원본 (RecordLine 이 가리킴)
  std::vector<uav_sword::RecordLine> recs;
  std::vector<int> line_index;  // recs[k] 가 원본 몇 번째 줄인가
};

inline Recording load_recording(const std::string& name) {
  Recording r;
  r.lines = read_lines(data_path(name));
  for (std::size_t i = 0; i < r.lines.size(); ++i) {
    uav_sword::RecordLine rl;
    if (uav_sword::parse_record_line(r.lines[i].data(), r.lines[i].size(), rl)) {
      r.recs.push_back(rl);
      r.line_index.push_back(static_cast<int>(i));
    }
  }
  return r;
}

}  // namespace testutil
