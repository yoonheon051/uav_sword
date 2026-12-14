// UDP 수신 소켓 (Windows Winsock / POSIX). 논블로킹 + select 로 기다린다.
#pragma once

#include <cstdint>
#include <string>

namespace uav_sword {

class UdpReceiver {
 public:
  UdpReceiver() = default;
  ~UdpReceiver();
  UdpReceiver(const UdpReceiver&) = delete;
  UdpReceiver& operator=(const UdpReceiver&) = delete;

  bool open(std::uint16_t port, std::string& err);
  // timeout_s 까지 읽을 것이 생기길 기다린다. 1 = 있음, 0 = 시간 초과, -1 = 오류
  int wait(double timeout_s) noexcept;
  // 받은 바이트 수, 0 = 지금은 없음, -1 = 오류
  int recv(char* buf, int cap) noexcept;

 private:
  std::intptr_t sock_ = -1;
  [[maybe_unused]] bool wsa_ = false;  // Windows 에서만 씀
};

}  // namespace uav_sword
