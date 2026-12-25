#ifndef CAR_HOST__TELEMETRY_CACHE_HPP_
#define CAR_HOST__TELEMETRY_CACHE_HPP_

#include <algorithm>
#include <cstdint>
#include <mutex>

namespace car_host
{

struct TelemetrySnapshot
{
  bool odom_seen = false;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  int64_t odom_age_ms = -1;
  double odom_hz = 0.0;
  uint64_t odom_count = 0;

  bool status_seen = false;
  int status_value = 0;
  bool fault = false;
  bool low_battery = false;
  int64_t status_age_ms = -1;
  double status_hz = 0.0;
  uint64_t status_count = 0;

  bool battery_seen = false;
  double battery_v = 0.0;
  int64_t battery_age_ms = -1;
  double battery_hz = 0.0;
  uint64_t battery_count = 0;

  bool odom_fresh = false;
  bool status_fresh = false;
  bool battery_fresh = false;
  bool robot_link = false;
};

// 遥测缓存：ROS 回调只做拷贝更新；HTTP/WS 线程调用 snapshot() 在锁内拿一份结构体，
// 序列化在锁外完成。这里不依赖 ROS，方便直接用注入时间戳做单测。
class TelemetryCache
{
public:
  explicit TelemetryCache(
    int64_t odom_timeout_ms = 500,
    int64_t status_timeout_ms = 3000,
    int64_t battery_timeout_ms = 5000)
  : odom_timeout_ms_(std::max<int64_t>(1, odom_timeout_ms)),
    status_timeout_ms_(std::max<int64_t>(1, status_timeout_ms)),
    battery_timeout_ms_(std::max<int64_t>(1, battery_timeout_ms))
  {
  }

  void updateOdom(
    double x, double y, double yaw, double vx, double vy, double wz, int64_t now_ms)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    odom_seen_ = true;
    x_ = x;
    y_ = y;
    yaw_ = yaw;
    vx_ = vx;
    vy_ = vy;
    wz_ = wz;
    updateRate(odom_last_ms_, odom_hz_, odom_count_, now_ms);
  }

  void updateStatus(int value, int64_t now_ms)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    status_seen_ = true;
    status_value_ = value;
    updateRate(status_last_ms_, status_hz_, status_count_, now_ms);
  }

  void updateBattery(double voltage, int64_t now_ms)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    battery_seen_ = true;
    battery_v_ = voltage;
    updateRate(battery_last_ms_, battery_hz_, battery_count_, now_ms);
  }

  TelemetrySnapshot snapshot(int64_t now_ms) const
  {
    TelemetrySnapshot s;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      s.odom_seen = odom_seen_;
      s.x = x_;
      s.y = y_;
      s.yaw = yaw_;
      s.vx = vx_;
      s.vy = vy_;
      s.wz = wz_;
      s.odom_hz = odom_hz_;
      s.odom_count = odom_count_;
      s.status_seen = status_seen_;
      s.status_value = status_value_;
      s.fault = (status_value_ & 2) != 0;
      s.low_battery = (status_value_ & 1) != 0;
      s.status_hz = status_hz_;
      s.status_count = status_count_;
      s.battery_seen = battery_seen_;
      s.battery_v = battery_v_;
      s.battery_hz = battery_hz_;
      s.battery_count = battery_count_;

      s.odom_age_ms = odom_seen_ ? std::max<int64_t>(0, now_ms - odom_last_ms_) : -1;
      s.status_age_ms = status_seen_ ? std::max<int64_t>(0, now_ms - status_last_ms_) : -1;
      s.battery_age_ms = battery_seen_ ? std::max<int64_t>(0, now_ms - battery_last_ms_) : -1;
    }

    if (!s.odom_seen || s.odom_age_ms > 3000) {
      s.odom_hz = 0.0;
    }
    if (!s.status_seen || s.status_age_ms > 3000) {
      s.status_hz = 0.0;
    }
    if (!s.battery_seen || s.battery_age_ms > 5000) {
      s.battery_hz = 0.0;
    }
    s.odom_fresh = s.odom_seen && s.odom_age_ms <= odom_timeout_ms_;
    s.status_fresh = s.status_seen && s.status_age_ms <= status_timeout_ms_;
    s.battery_fresh = s.battery_seen && s.battery_age_ms <= battery_timeout_ms_;
    s.robot_link = s.odom_fresh;
    return s;
  }

  int64_t odomTimeoutMs() const {return odom_timeout_ms_;}

private:
  static void updateRate(
    int64_t & last_ms, double & hz, uint64_t & count, int64_t now_ms)
  {
    if (last_ms > 0 && now_ms > last_ms) {
      const double inst = 1000.0 / static_cast<double>(now_ms - last_ms);
      hz = (hz <= 0.0) ? inst : (0.2 * inst + 0.8 * hz);
    }
    last_ms = now_ms;
    count++;
  }

  mutable std::mutex mutex_;
  const int64_t odom_timeout_ms_;
  const int64_t status_timeout_ms_;
  const int64_t battery_timeout_ms_;

  bool odom_seen_ = false;
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;
  double vx_ = 0.0;
  double vy_ = 0.0;
  double wz_ = 0.0;
  int64_t odom_last_ms_ = 0;
  double odom_hz_ = 0.0;
  uint64_t odom_count_ = 0;

  bool status_seen_ = false;
  int status_value_ = 0;
  int64_t status_last_ms_ = 0;
  double status_hz_ = 0.0;
  uint64_t status_count_ = 0;

  bool battery_seen_ = false;
  double battery_v_ = 0.0;
  int64_t battery_last_ms_ = 0;
  double battery_hz_ = 0.0;
  uint64_t battery_count_ = 0;
};

}  // namespace car_host

#endif  // CAR_HOST__TELEMETRY_CACHE_HPP_