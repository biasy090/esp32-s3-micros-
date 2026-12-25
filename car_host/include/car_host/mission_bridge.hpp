#ifndef CAR_HOST__MISSION_BRIDGE_HPP_
#define CAR_HOST__MISSION_BRIDGE_HPP_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "car_host/action/run_mission.hpp"
#include "car_host/srv/submit_cmd.hpp"

namespace car_host
{

enum class MissionState
{
  Idle,
  Starting,
  Running,
  CancelRequested,
  Terminated,
  CancelUnconfirmed
};

const char * toString(MissionState state);

struct MissionParams
{
  int repeats = 1;
  double dist_m = 0.5;
  double scale = 1.0;
};

struct MissionStatus
{
  MissionState state = MissionState::Idle;
  bool accepted = false;
  bool cancel_requested = false;
  bool cancel_accepted = false;
  bool terminal_confirmed = false;
  bool success = false;
  std::string summary;
  std::string error;

  int goal_repeats = 0;
  double goal_dist_m = 0.0;
  double goal_scale = 0.0;

  int run_idx = 0;
  int repeats = 0;
  int stage_no = 0;
  std::string stage_name;
  double progress = 0.0;
  double fwd = 0.0;
  double lat = 0.0;
  double dyaw_deg = 0.0;
  double elapsed_s = 0.0;

  int64_t started_at_ms = 0;
  int64_t finished_at_ms = 0;
};

struct GatewayResult
{
  bool ok = false;
  bool service_ready = false;
  bool timeout = false;
  std::string message;
};

// 网关服务客户端：/api/cmd 转发 manual 指令，/api/stop 调用 revoke。
// 只做短等待（<=300ms），且只在 HTTP 工作线程里调用；ROS 回调由主 executor 处理。
class GatewayBridge
{
public:
  GatewayBridge(
    rclcpp::Node * node,
    const std::string & submit_service = "/car_gateway/submit_cmd",
    const std::string & revoke_service = "/car_gateway/revoke");

  GatewayResult submitManual(double vx, double vy, double wz, double lease_s);
  GatewayResult revoke();

private:
  using SubmitCmd = car_host::srv::SubmitCmd;
  using Trigger = std_srvs::srv::Trigger;

  rclcpp::Client<SubmitCmd>::SharedPtr submit_cli_;
  rclcpp::Client<Trigger>::SharedPtr revoke_cli_;
};

// Action 客户端桥：
//   IDLE -> STARTING -> RUNNING -> TERMINATED
//                \-> CANCEL_REQUESTED -> TERMINATED
//                                      \-> CANCEL_UNCONFIRMED（等终态兜底超时）
// 取消返回“已受理”不等于任务已停；只有 result_callback 到来才算 terminal_confirmed。
class MissionBridge
{
public:
  using RunMission = car_host::action::RunMission;
  using GoalHandle = rclcpp_action::ClientGoalHandle<RunMission>;
  using Feedback = RunMission::Feedback;
  using Result = RunMission::Result;
  using CancelResponse = action_msgs::srv::CancelGoal::Response;

  MissionBridge(
    rclcpp::Node * node,
    const std::string & action_name = "/run_mission",
    double goal_response_timeout_s = 4.0,
    double cancel_timeout_s = 5.0,
    double run_timeout_s = 900.0);
  ~MissionBridge();

  MissionBridge(const MissionBridge &) = delete;
  MissionBridge & operator=(const MissionBridge &) = delete;

  void stop();

  bool start(const MissionParams & params, std::string & err);
  // 返回 true 表示取消请求已发出/已在等待；false 表示当前没有活动任务。
  bool cancel(std::string & info);
  MissionStatus status() const;

private:
  void watchdogLoop();
  void onGoalResponse(uint64_t gen, const GoalHandle::SharedPtr & handle);
  void onFeedback(uint64_t gen, const std::shared_ptr<const Feedback> & feedback);
  void onResult(
    uint64_t gen, rclcpp_action::ResultCode code,
    const std::shared_ptr<Result> & result);
  void onCancelResponse(uint64_t gen, const CancelResponse::SharedPtr & response);
  void sendCancel(const GoalHandle::SharedPtr & handle, uint64_t gen);

  rclcpp_action::Client<RunMission>::SharedPtr action_client_;

  mutable std::mutex mutex_;
  std::condition_variable stop_cv_;
  bool stop_ = false;
  std::thread watchdog_;

  MissionStatus status_;
  uint64_t gen_ = 0;
  GoalHandle::SharedPtr goal_handle_;
  bool cancel_sent_ = false;
  double start_s_ = 0.0;
  double run_started_s_ = 0.0;
  double cancel_requested_s_ = 0.0;
  double goal_response_timeout_s_ = 4.0;
  double cancel_timeout_s_ = 5.0;
  double run_timeout_s_ = 900.0;
};

}  // namespace car_host

#endif  // CAR_HOST__MISSION_BRIDGE_HPP_