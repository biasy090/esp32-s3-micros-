#ifndef CAR_HOST__SNAPSHOT_RING_HPP_
#define CAR_HOST__SNAPSHOT_RING_HPP_

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <vector>

namespace car_host
{

// 一条 10Hz 诊断快照，用于故障黑匣子；时间戳为 Unix epoch 毫秒。
struct TelemetrySample
{
  int64_t t_ms = 0;
  double x = 0.0;
  double y = 0.0;
  double yaw_deg = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  double volt = 0.0;
  int32_t status = 0;
  double cmd_vx = 0.0;
  double cmd_vy = 0.0;
  double cmd_wz = 0.0;
};

// 固定容量环形缓冲：保留最近 N 条快照，覆盖最旧数据。
// 与无锁 SPSC RingBuffer 不同，这里需要随时“整段拷贝”而不消费，
// 所以用一把很短的互斥锁；只在 10Hz 定时器和故障触发时访问，开销可忽略。
class SnapshotRing
{
public:
  explicit SnapshotRing(std::size_t capacity)
  : capacity_(capacity == 0 ? 1 : capacity), buffer_(capacity_)
  {
  }

  void push(const TelemetrySample & sample)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (count_ < capacity_) {
      buffer_[(head_ + count_) % capacity_] = sample;
      ++count_;
    } else {
      buffer_[head_] = sample;
      head_ = (head_ + 1) % capacity_;
    }
  }

  std::vector<TelemetrySample> snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<TelemetrySample> out;
    out.reserve(count_);
    for (std::size_t i = 0; i < count_; ++i) {
      out.push_back(buffer_[(head_ + i) % capacity_]);
    }
    return out;
  }

  std::size_t size() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return count_;
  }

  std::size_t capacity() const {return capacity_;}

  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    head_ = 0;
    count_ = 0;
  }

private:
  std::size_t capacity_;
  std::vector<TelemetrySample> buffer_;
  mutable std::mutex mutex_;
  std::size_t head_ = 0;
  std::size_t count_ = 0;
};

}  // namespace car_host

#endif  // CAR_HOST__SNAPSHOT_RING_HPP_