#ifndef CAR_HOST__LIVE_FRAME_HPP_
#define CAR_HOST__LIVE_FRAME_HPP_

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace car_host
{

// 单生产者（10Hz ROS 定时器）写最新快照帧；多消费者（每条 WebSocket 连接线程）
// 只读取最新一帧，慢客户端会自然跳帧，不阻塞生产者和其它连接。
class LiveFrameSlot
{
public:
  struct Frame
  {
    uint64_t seq = 0;
    std::shared_ptr<const std::string> json;
  };

  void publish(std::string json)
  {
    auto payload = std::make_shared<const std::string>(std::move(json));
    std::lock_guard<std::mutex> lock(mutex_);
    ++seq_;
    latest_.seq = seq_;
    latest_.json = std::move(payload);
  }

  Frame latest() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_;
  }

private:
  mutable std::mutex mutex_;
  uint64_t seq_ = 0;
  Frame latest_;
};

}  // namespace car_host

#endif  // CAR_HOST__LIVE_FRAME_HPP_