#ifndef CAR_HOST__RING_BUFFER_HPP_
#define CAR_HOST__RING_BUFFER_HPP_

#include <array>
#include <atomic>
#include <cstddef>

namespace car_host
{

// 单生产者单消费者无锁环形缓冲（容量必须是 2 的幂）。
// push/pop 可在不同线程并发调用；size()/empty()/full() 仅作粗略观测。
template<typename T, std::size_t N>
class RingBuffer
{
public:
  static_assert(N > 0, "capacity must be > 0");
  static_assert((N & (N - 1)) == 0, "capacity must be a power of two");

  bool push(const T & value)
  {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    if (head - tail == N) {
      return false;
    }
    buffer_[head & kMask] = value;
    head_.store(head + 1, std::memory_order_release);
    return true;
  }

  bool pop(T & out)
  {
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    const std::size_t head = head_.load(std::memory_order_acquire);
    if (head == tail) {
      return false;
    }
    out = buffer_[tail & kMask];
    tail_.store(tail + 1, std::memory_order_release);
    return true;
  }

  std::size_t size() const
  {
    const std::size_t head = head_.load(std::memory_order_acquire);
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    return head - tail;
  }

  bool empty() const {return size() == 0;}
  bool full() const {return size() == N;}
  constexpr std::size_t capacity() const {return N;}

  // 只允许在没有并发访问时调用
  void clear()
  {
    tail_.store(head_.load(std::memory_order_relaxed), std::memory_order_release);
  }

private:
  static constexpr std::size_t kMask = N - 1;
  std::array<T, N> buffer_{};
  alignas(64) std::atomic<std::size_t> head_{0};
  alignas(64) std::atomic<std::size_t> tail_{0};
};

}  // namespace car_host

#endif  // CAR_HOST__RING_BUFFER_HPP_