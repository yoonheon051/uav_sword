#include "udp.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <cstring>

namespace uav_sword {

#ifdef _WIN32
using sock_t = SOCKET;
static sock_t as_sock(std::intptr_t s) { return static_cast<sock_t>(s); }
#else
using sock_t = int;
static sock_t as_sock(std::intptr_t s) { return static_cast<sock_t>(s); }
#endif

UdpReceiver::~UdpReceiver() {
  if (sock_ != -1) {
#ifdef _WIN32
    closesocket(as_sock(sock_));
#else
    ::close(as_sock(sock_));
#endif
  }
#ifdef _WIN32
  if (wsa_) WSACleanup();
#endif
}

bool UdpReceiver::open(std::uint16_t port, std::string& err) {
#ifdef _WIN32
  WSADATA wsa;
  if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
    err = "WSAStartup 실패";
    return false;
  }
  wsa_ = true;
#endif
  sock_t s = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
#ifdef _WIN32
  if (s == INVALID_SOCKET) {
#else
  if (s < 0) {
#endif
    err = "socket() 실패";
    return false;
  }
  sock_ = static_cast<std::intptr_t>(s);
  int yes = 1;
  ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&yes), sizeof yes);
  // 워치는 약 100 Hz. 잠깐 밀려도 버리지 않게 받기 버퍼를 넉넉히
  int rcvbuf = 1 << 18;
  ::setsockopt(s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&rcvbuf), sizeof rcvbuf);
  sockaddr_in addr;
  std::memset(&addr, 0, sizeof addr);
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  if (::bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof addr) != 0) {
    err = "bind() 실패 (포트 " + std::to_string(port) + " 을 다른 프로그램이 쓰는 중일 수 있다)";
    return false;
  }
#ifdef _WIN32
  u_long nb = 1;
  ioctlsocket(s, FIONBIO, &nb);
#else
  const int fl = fcntl(s, F_GETFL, 0);
  fcntl(s, F_SETFL, fl | O_NONBLOCK);
#endif
  return true;
}

int UdpReceiver::wait(double timeout_s) noexcept {
  if (sock_ == -1) return -1;
  if (timeout_s < 0.0) timeout_s = 0.0;
  fd_set rd;
  FD_ZERO(&rd);
  FD_SET(as_sock(sock_), &rd);
  timeval tv;
  tv.tv_sec = static_cast<long>(timeout_s);
  tv.tv_usec = static_cast<long>((timeout_s - static_cast<double>(tv.tv_sec)) * 1e6);
#ifdef _WIN32
  const int r = ::select(0, &rd, nullptr, nullptr, &tv);
#else
  const int r = ::select(as_sock(sock_) + 1, &rd, nullptr, nullptr, &tv);
  if (r < 0 && errno == EINTR) return 0;
#endif
  return r > 0 ? 1 : (r == 0 ? 0 : -1);
}

int UdpReceiver::recv(char* buf, int cap) noexcept {
  if (sock_ == -1) return -1;
#ifdef _WIN32
  const int n = ::recvfrom(as_sock(sock_), buf, cap, 0, nullptr, nullptr);
  if (n == SOCKET_ERROR) {
    const int e = WSAGetLastError();
    // WSAEMSGSIZE: 너무 긴 패킷 (잘림) -> 버림. WSAECONNRESET: 예전 ICMP 오류 -> 무시
    if (e == WSAEWOULDBLOCK || e == WSAEMSGSIZE || e == WSAECONNRESET) return 0;
    return -1;
  }
  return n;
#else
  const auto n = ::recvfrom(as_sock(sock_), buf, static_cast<size_t>(cap), 0, nullptr, nullptr);
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return 0;
    return -1;
  }
  return static_cast<int>(n);
#endif
}

}  // namespace uav_sword
