#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "car_host/srv/submit_cmd.hpp"

#include "car_host/safety_core.hpp"

// car_gateway（M0 骨架）：
//   - 唯一 /cmd_vel 发布者，20Hz 固定节拍发布（无有效指令/断链/fault/租约过期 → 零速）
//   - 令牌仲裁 + odom 看门狗 + fault 锁存都在 SafetyCore（纯逻辑，已单测）
//   - 注意：这只是 L1；gateway 自己挂掉时靠固件 L0 10ms 看门狗兜底（M0.5 补丁）
namespace
{

double monotonicSeconds()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

double yawFromQuaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

car_host::ControlSource parseSource(const std::string & name)
{
  if (name == "manual") {return car_host::ControlSource::Manual;}
  if (name == "mission") {return car_host::ControlSource::Mission;}
  return car_host::ControlSource::None;
}

}  // namespace

class CarGatewayNode : public rclcpp::Node
{
public:
  CarGatewayNode()
  : rclcpp::Node("car_gateway")
  {
    car_host::SafetyParams params;
    params.odom_timeout_s = declare_parameter<double>("odom_timeout_s", params.odom_timeout_s);
    params.token_lease_s = declare_parameter<double>("token_lease_s", params.token_lease_s);
    params.max_cmd_lease_s = declare_parameter<double>("max_cmd_lease_s", params.max_cmd_lease_s);
    params.min_cmd_lease_s = declare_parameter<double>("min_cmd_lease_s", params.min_cmd_lease_s);
    params.max_vxy = declare_parameter<double>("max_vxy", params.max_vxy);
    params.max_wz = declare_parameter<double>("max_wz", params.max_wz);
    publish_hz_ = declare_parameter<double>("publish_hz", 20.0);
    if (publish_hz_ < 1.0) {publish_hz_ = 1.0;}
    core_ = car_host::SafetyCore(params);

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {onOdom(*msg);});
    status_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/status", qos,
      [this](const std_msgs::msg::Int32::SharedPtr msg) {onStatus(*msg);});
    batt_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/battery_voltage", qos,
      [this](const std_msgs::msg::Float32::SharedPtr msg) {onBattery(*msg);});

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", qos);

    submit_srv_ = create_service<car_host::srv::SubmitCmd>(
      "~/submit_cmd",
      [this](
        const std::shared_ptr<car_host::srv::SubmitCmd::Request> req,
        std::shared_ptr<car_host::srv::SubmitCmd::Response> res) {handleSubmit(*req, *res);});
    revoke_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/revoke",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        (void)req;
        handleRevoke(*res);
      });

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_hz_), [this]() {publishTick();});

    RCLCPP_INFO(
      get_logger(),
      "car_gateway started: odom_timeout=%.2fs token_lease=%.2fs max_vxy=%.2f max_wz=%.2f "
      "publish=%.0fHz services=~/submit_cmd ~/revoke",
      params.odom_timeout_s, params.token_lease_s, params.max_vxy, params.max_wz, publish_hz_);
  }

private:
  void onOdom(const nav_msgs::msg::Odometry & msg)
  {
    const double now_s = monotonicSeconds();
    const auto & q = msg.pose.pose.orientation;
    std::lock_guard<std::mutex> lock(mutex_);
    core_.onOdom(now_s);
    last_x_ = msg.pose.pose.position.x;
    last_y_ = msg.pose.pose.position.y;
    last_yaw_ = yawFromQuaternion(q.x, q.y, q.z, q.w);
    odom_count_++;
  }

  void onStatus(const std_msgs::msg::Int32 & msg)
  {
    const bool fault = (msg.data & 2) != 0;
    const bool low = (msg.data & 1) != 0;
    std::lock_guard<std::mutex> lock(mutex_);
    if (fault && !core_.faultLatched()) {
      RCLCPP_WARN(get_logger(), "/status bit1=1：固件保护锁存，网关进入 FAULT 并输出零速");
    }
    core_.onFault(fault);
    core_.onLowVoltage(low);
  }

  void onBattery(const std_msgs::msg::Float32 & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    battery_v_ = msg.data;
  }

  void handleSubmit(
    const car_host::srv::SubmitCmd::Request & req,
    car_host::srv::SubmitCmd::Response & res)
  {
    const double now_s = monotonicSeconds();
    std::lock_guard<std::mutex> lock(mutex_);
    const auto src = parseSource(req.source);
    if (src == car_host::ControlSource::None) {
      res.accepted = false;
      res.reason = "bad source (use manual|mission)";
      return;
    }
    if (!core_.grantToken(src, now_s)) {
      res.accepted = false;
      res.reason = "token held by another source";
      return;
    }
    const car_host::VelocityCmd cmd{req.vx, req.vy, req.wz};
    if (!core_.submitCmd(src, cmd, req.lease_s, now_s)) {
      res.accepted = false;
      res.reason = "cmd rejected (non-finite)/lease invalid";
      return;
    }
    res.accepted = true;
    res.reason = "accepted";
  }

  void handleRevoke(std_srvs::srv::Trigger::Response & res)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    core_.revoke(car_host::ControlSource::None);
    publishZero();
    res.success = true;
    res.message = "token revoked, zero cmd published";
  }

  void publishZero()
  {
    geometry_msgs::msg::Twist zero;
    cmd_pub_->publish(zero);
  }

  void publishTick()
  {
    const double now_s = monotonicSeconds();
    car_host::SafetyOutput out;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      out = core_.tick(now_s);
      if (out.reason != last_reason_) {
        if (out.reason == car_host::StopReason::None) {
          RCLCPP_INFO(
            get_logger(), "输出运行: vx=%+.2f vy=%+.2f wz=%+.2f (来源 %s)",
            out.cmd.vx, out.cmd.vy, out.cmd.wz, car_host::toString(core_.tokenOwner()));
        } else {
          RCLCPP_INFO(
            get_logger(), "输出零速: 原因=%s (odom=%lu, 电压=%.2fV)",
            car_host::toString(out.reason), static_cast<unsigned long>(odom_count_), battery_v_);
        }
        last_reason_ = out.reason;
      }
    }
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = out.cmd.vx;
    cmd.linear.y = out.cmd.vy;
    cmd.angular.z = out.cmd.wz;
    cmd_pub_->publish(cmd);
    pub_count_++;
  }

  car_host::SafetyCore core_;
  std::mutex mutex_;
  double publish_hz_ = 20.0;
  double battery_v_ = 0.0;
  double last_x_ = 0.0, last_y_ = 0.0, last_yaw_ = 0.0;
  uint64_t odom_count_ = 0;
  uint64_t pub_count_ = 0;
  car_host::StopReason last_reason_ = car_host::StopReason::NoToken;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr batt_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Service<car_host::srv::SubmitCmd>::SharedPtr submit_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr revoke_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CarGatewayNode>());
  rclcpp::shutdown();
  return 0;
}