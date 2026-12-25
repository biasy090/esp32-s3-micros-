#ifndef CAR_HOST__SAFETY_CORE_HPP_
#define CAR_HOST__SAFETY_CORE_HPP_

#include <cmath>

namespace car_host
{

enum class ControlSource
{
  None = 0,
  Manual = 1,
  Mission = 2
};

struct VelocityCmd
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

struct SafetyParams
{
  double odom_timeout_s = 0.3;   // 超过这么久没收到 odom → 零速
  double token_lease_s = 0.3;    // 控制令牌租约（每次 submit 续期）
  double max_cmd_lease_s = 1.0;  // 单条指令最长租约
  double min_cmd_lease_s = 0.05;
  double max_vxy = 0.6;
  double max_wz = 2.0;
};

enum class StopReason
{
  None = 0,
  FaultLatched,
  OdomStale,
  NoToken,
  LeaseExpired
};

struct SafetyOutput
{
  VelocityCmd cmd{};
  StopReason reason = StopReason::NoToken;

  bool moving() const {return reason == StopReason::None;}
};

inline const char * toString(ControlSource src)
{
  switch (src) {
    case ControlSource::Manual: return "manual";
    case ControlSource::Mission: return "mission";
    default: return "none";
  }
}

inline const char * toString(StopReason reason)
{
  switch (reason) {
    case StopReason::None: return "running";
    case StopReason::FaultLatched: return "fault_latched";
    case StopReason::OdomStale: return "odom_stale";
    case StopReason::NoToken: return "no_token";
    case StopReason::LeaseExpired: return "lease_expired";
  }
  return "unknown";
}

// 网关守门逻辑（纯逻辑、注入时间，方便单测）。
//
// 注意：这里只是 L1 上层“更快停机 + 控制权仲裁”，不是安全兜底。
// gateway 进程崩了/被 OOM 杀了这里什么都不会执行，真正兜底在 ESP32 固件的
// 10 ms 实时看门狗（见 car_host_design.md 3.5）。所以本类永远不需要信任网络
// 或本进程的存活，只负责在它还活着时尽快把速度归零。
class SafetyCore
{
public:
  explicit SafetyCore(const SafetyParams & params = SafetyParams{})
  : params_(params) {}

  void onOdom(double now_s)
  {
    has_odom_ = true;
    last_odom_s_ = now_s;
  }

  void onFault(bool fault)
  {
    if (fault) {
      fault_latched_ = true;
    }
  }

  void onLowVoltage(bool low) {low_voltage_ = low;}

  void clearFault() {fault_latched_ = false;}

  // 申请/续租控制权令牌；被其他来源持有且未过期时返回 false
  bool grantToken(ControlSource src, double now_s)
  {
    if (src == ControlSource::None) {
      return false;
    }
    if (owner_ != ControlSource::None && owner_ != src && now_s <= token_expiry_s_) {
      return false;
    }
    owner_ = src;
    token_expiry_s_ = now_s + params_.token_lease_s;
    return true;
  }

  // 提交速度指令：必须持有令牌；会校验有限值、限幅并续令牌
  bool submitCmd(
    ControlSource src, const VelocityCmd & cmd, double lease_s, double now_s)
  {
    if (src == ControlSource::None || owner_ != src || now_s > token_expiry_s_) {
      return false;
    }
    if (!std::isfinite(cmd.vx) || !std::isfinite(cmd.vy) || !std::isfinite(cmd.wz)) {
      return false;
    }
    if (!std::isfinite(lease_s)) {
      return false;
    }
    double lease = (lease_s <= 0.0) ? params_.token_lease_s : lease_s;
    if (lease > params_.max_cmd_lease_s) {
      lease = params_.max_cmd_lease_s;
    }
    if (lease < params_.min_cmd_lease_s) {
      lease = params_.min_cmd_lease_s;
    }
    token_expiry_s_ = now_s + params_.token_lease_s;
    cmd_ = clampCmd(cmd);
    cmd_expiry_s_ = now_s + lease;
    has_cmd_ = true;
    return true;
  }

  // 主动释放（src=None 表示无论谁持有都收回，用于急停）
  void revoke(ControlSource src)
  {
    if (src == ControlSource::None || src == owner_) {
      releaseToken();
    }
  }

  // 每个发布周期调用：决定这一拍输出什么（非 running 一律零速）
  SafetyOutput tick(double now_s)
  {
    SafetyOutput out{};
    if (fault_latched_) {
      out.reason = StopReason::FaultLatched;
      return out;
    }
    if (!has_odom_ || (now_s - last_odom_s_) > params_.odom_timeout_s) {
      out.reason = StopReason::OdomStale;
      return out;
    }
    if (owner_ == ControlSource::None) {
      out.reason = StopReason::NoToken;
      return out;
    }
    if (now_s > token_expiry_s_ || !has_cmd_ || now_s > cmd_expiry_s_) {
      releaseToken();
      out.reason = StopReason::LeaseExpired;
      return out;
    }
    out.cmd = cmd_;
    out.reason = StopReason::None;
    return out;
  }

  ControlSource tokenOwner() const {return owner_;}
  bool faultLatched() const {return fault_latched_;}
  bool lowVoltage() const {return low_voltage_;}
  bool hasOdom() const {return has_odom_;}
  const SafetyParams & params() const {return params_;}

private:
  VelocityCmd clampCmd(const VelocityCmd & cmd) const
  {
    VelocityCmd out = cmd;
    out.vx = clamp(out.vx, params_.max_vxy);
    out.vy = clamp(out.vy, params_.max_vxy);
    out.wz = clamp(out.wz, params_.max_wz);
    return out;
  }

  static double clamp(double v, double limit)
  {
    if (v > limit) {return limit;}
    if (v < -limit) {return -limit;}
    return v;
  }

  void releaseToken()
  {
    owner_ = ControlSource::None;
    token_expiry_s_ = 0.0;
    cmd_expiry_s_ = 0.0;
    has_cmd_ = false;
    cmd_ = VelocityCmd{};
  }

  SafetyParams params_;
  bool has_odom_ = false;
  double last_odom_s_ = 0.0;
  bool fault_latched_ = false;
  bool low_voltage_ = false;
  ControlSource owner_ = ControlSource::None;
  double token_expiry_s_ = 0.0;
  double cmd_expiry_s_ = 0.0;
  bool has_cmd_ = false;
  VelocityCmd cmd_{};
};

}  // namespace car_host

#endif  // CAR_HOST__SAFETY_CORE_HPP_