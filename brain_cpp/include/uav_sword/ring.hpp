// 크기가 정해진 원형 버퍼. 처음에 한 번 잡고 실시간 루프에서는 메모리를 새로 잡지 않는다.
#pragma once

#include <array>
#include <cstddef>

namespace uav_sword {

template <typename T, std::size_t N>
class Ring {
 public:
  static_assert(N > 0, "Ring 크기는 1 이상");

  std::size_t size() const noexcept { return size_; }
  bool empty() const noexcept { return size_ == 0; }
  bool full() const noexcept { return size_ == N; }
  static constexpr std::size_t capacity() noexcept { return N; }

  // 가득 차 있으면 가장 오래된 것을 버린다.
  void push_back(const T& v) noexcept {
    if (full()) pop_front();
    buf_[(head_ + size_) % N] = v;
    ++size_;
  }
  void pop_front() noexcept {
    if (size_ == 0) return;
    head_ = (head_ + 1) % N;
    --size_;
  }
  void clear() noexcept { head_ = size_ = 0; }
  // 0 = 가장 오래된 것
  const T& operator[](std::size_t i) const noexcept { return buf_[(head_ + i) % N]; }
  const T& front() const noexcept { return buf_[head_]; }
  const T& back() const noexcept { return buf_[(head_ + size_ - 1) % N]; }

 private:
  std::array<T, N> buf_{};
  std::size_t head_ = 0;
  std::size_t size_ = 0;
};

}  // namespace uav_sword
