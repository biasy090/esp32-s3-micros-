#include "car_host/mission_bridge.hpp"

#include <chrono>
#include <exception>
#include <string>
#include <utility>

#include "action_msgs/srv/cancel_goal.hpp"

namespace car_host
{
namespace
{

double monotonicSeconds()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

int64_t wallNowMs()
{
  using clock = std::chrono::system_clock;
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    clock::now().time_since_epoch()).count();
}

constexpr int kCancelOk = 0;

}  // namespace

const char * toString(MissionState state)
{
  switch (state) {
    case MissionState::Idle: return "idle";
    case MissionState::Starting: return "starting";
    case MissionState::Running: return "running";
    case MissionState::CancelRequested: return "cancel_requested";
    case MissionState::Terminated: return "terminated";
    case MissionState::CancelUnconfirmed: return "cancel_unconfirmed";
  }
  return "idle";
}

// ---------------- GatewayBridge ----------------

GatewayBridge::GatewayBridge(
  rclcpp::Node * node,
  const std::string & submit_service,
  const std::string & revoke_service)
{
  submit_cli_ = node->create_client<SubmitCmd>(submit_service);
  revoke_cli_ = node->create_client<Trigger>(revoke_service);
}

GatewayResult GatewayBridge::submitManual(
  double vx, double vy, double wz, double lease_s)
{
  GatewayResult out;
  if (!submit_cli_ || !submit_cli_->service_is_ready()) {
    out.message = "gateway submit_cmd service not ready";
    return out;
  }
  out.service_ready = true;
  auto req = std::make_shared<SubmitCmd::Request>();
  req->source = "manual";
  req->vx = vx;
  req->vy = vy;
  req->wz = wz;
  req->lease_s = lease_s;
  try {
    auto future = submit_cli_->async_send_request(req);
    if (future.wait_for(std::chrono::milliseconds(300)) != std::future_status::ready) {
      out.timeout = true;
      out.message = "gateway submit_cmd response timeout";
      return out;
    }
    auto res = future.get();
    if (!res) {
      out.message = "empty submit_cmd response";
      return out;
    }
    out.ok = res->accepted;
    out.message = res->reason;
  } catch (const std::exception & e) {
    out.message = std::string("submit_cmd exception: ") + e.what();
  }
  return out;
}

GatewayResult GatewayBridge::revoke()
{
  GatewayResult out;
  if (!revoke_cli_ || !revoke_cli_->service_is_ready()) {
    out.message = "gateway revoke service not ready";
    return out;
  }
  out.service_ready = true;
  auto req = std::make_shared<Trigger::Request>();
  try {
    auto future = revoke_cli_->async_send_request(req);
    if (future.wait_for(std::chrono::milliseconds(300)) != std::future_status::ready) {
      out.timeout = true;
      out.message = "gateway revoke response timeout";
      return out;
    }
    auto res = future.get();
    if (!res) {
      out.message = "empty revoke response";
      return out;
    }
    out.ok = res->success;
    out.message = res->message;
  } catch (const std::exception & e) {
    out.message = std::string("revoke exception: ") + e.what();
  }
  return out;
}

// ---------------- MissionBridge ----------------

MissionBridge::MissionBridge(
  rclcpp::Node * node,
  const std::string & action_name,
  double goal_response_timeout_s,
  double cancel_timeout_s,
  double run_timeout_s)
: goal_response_timeout_s_(goal_response_timeout_s > 0.1 ? goal_response_timeout_s : 4.0),
  cancel_timeout_s_(cancel_timeout_s > 0.1 ? cancel_timeout_s : 5.0),
  run_timeout_s_(run_timeout_s > 0.0 ? run_timeout_s : 0.0)
{
  action_client_ = rclcpp_action::create_client<RunMission>(node, action_name);
  watchdog_ = std::thread(&MissionBridge::watchdogLoop, this);
}

MissionBridge::~MissionBridge()
{
  stop();
}

void MissionBridge::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_) {
      return;
    }
    stop_ = true;
  }
  stop_cv_.notify_all();
  if (watchdog_.joinable() && watchdog_.get_id() != std::this_thread::get_id()) {
    watchdog_.join();
  }
}

MissionStatus MissionBridge::status() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return status_;
}

bool MissionBridge::start(const MissionParams & params, std::string & err)
{
  if (!action_client_) {
    err = "action client 未初始化";
    return false;
  }
  if (!action_client_->action_server_is_ready()) {
    err = "action server /run_mission 尚未就绪";
    return false;
  }

  uint64_t gen = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (status_.state == MissionState::Starting ||
      status_.state == MissionState::Running ||
      status_.state == MissionState::CancelRequested)
    {
      err = std::string("已有进行中的任务（state=") + toString(status_.state) + "）";
      return false;
    }
    if (status_.state == MissionState::CancelUnconfirmed) {
      err = "上一个任务的取消尚未确认终态，请等待终态或重启 car_web";
      return false;
    }

    gen = ++gen_;
    status_ = MissionStatus{};
    status_.state = MissionState::Starting;
    status_.goal_repeats = params.repeats;
    status_.goal_dist_m = params.dist_m;
    status_.goal_scale = params.scale;
    status_.repeats = params.repeats;
    status_.started_at_ms = wallNowMs();
    goal_handle_.reset();
    cancel_sent_ = false;
    start_s_ = monotonicSeconds();
    run_started_s_ = 0.0;
    cancel_requested_s_ = 0.0;
  }

  RunMission::Goal goal;
  goal.repeats = static_cast<int32_t>(params.repeats);
  goal.dist_m = params.dist_m;
  goal.scale = params.scale;

  rclcpp_action::Client<RunMission>::SendGoalOptions options;
  options.goal_response_callback = [this, gen](const GoalHandle::SharedPtr & gh) {
      this->onGoalResponse(gen, gh);
    };
  options.feedback_callback =
    [this, gen](
    const GoalHandle::SharedPtr &,
    const std::shared_ptr<const Feedback> & fb) {
      this->onFeedback(gen, fb);
    };
  options.result_callback = [this, gen](const GoalHandle::WrappedResult & wr) {
      this->onResult(gen, wr.code, wr.result);
    };

  try {
    // 回调方式异步发送：不阻塞 HTTP 线程；goal 是否被接受由 callback 决定。
    (void)action_client_->async_send_goal(goal, options);
  } catch (const std::exception & e) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (gen == gen_) {
      status_.state = MissionState::Terminated;
      status_.terminal_confirmed = false;
      status_.error = std::string("发送 goal 失败: ") + e.what();
      status_.finished_at_ms = wallNowMs();
    }
    err = status_.error;
    return false;
  }
  return true;
}

bool MissionBridge::cancel(std::string & info)
{
  GoalHandle::SharedPtr gh;
  uint64_t gen = 0;
  bool need_send = false;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (status_.state == MissionState::Idle ||
      status_.state == MissionState::Terminated)
    {
      info = "当前没有进行中的任务";
      return false;
    }
    if (status_.state == MissionState::CancelUnconfirmed) {
      info = "取消尚未确认终态（等待终态或重启 car_web）";
      return true;
    }
    if (status_.state == MissionState::CancelRequested) {
      info = "取消请求已发出，等待终态确认";
      gen = gen_;
      gh = goal_handle_;
      need_send = (gh != nullptr && !cancel_sent_);
    } else {
      status_.cancel_requested = true;
      status_.cancel_accepted = false;
      status_.state = MissionState::CancelRequested;
      cancel_requested_s_ = monotonicSeconds();
      cancel_sent_ = false;
      gen = gen_;
      gh = goal_handle_;
      need_send = (gh != nullptr);
      info = (gh != nullptr) ? "取消请求已发出，等待终态确认" :
        "取消已记录：目标仍在等待 Action 响应";
    }
  }

  if (need_send && gh) {
    sendCancel(gh, gen);
  }
  return true;
}

void MissionBridge::onGoalResponse(uint64_t gen, const GoalHandle::SharedPtr & handle)
{
  bool stale = false;
  bool need_cancel = false;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (gen != gen_) {
      stale = true;
    } else if (!handle) {
      status_.state = MissionState::Terminated;
      status_.accepted = false;
      status_.terminal_confirmed = true;
      status_.success = false;
      status_.error = "Action 服务端拒绝了目标";
      status_.finished_at_ms = wallNowMs();
    } else {
      goal_handle_ = handle;
      status_.accepted = true;
      if (status_.state == MissionState::Starting) {
        status_.state = MissionState::Running;
        run_started_s_ = monotonicSeconds();
      } else if (status_.state == MissionState::CancelRequested) {
        cancel_sent_ = false;
        need_cancel = true;
      }
    }
  }

  if (stale && handle) {
    // 超时或已开启新一代任务后才收到旧 goal 的接受响应：马上取消，防止它继续跑。
    try {
      (void)action_client_->async_cancel_goal(handle);
    } catch (...) {
      // 旧 goal 可能已经终止，忽略
    }
    return;
  }
  if (need_cancel && handle) {
    sendCancel(handle, gen);
  }
}

void MissionBridge::onFeedback(
  uint64_t gen, const std::shared_ptr<const Feedback> & feedback)
{
  if (!feedback) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (gen != gen_) {
    return;
  }
  if (status_.state != MissionState::Running &&
    status_.state != MissionState::CancelRequested)
  {
    return;
  }
  status_.run_idx = feedback->run_idx;
  status_.repeats = feedback->repeats;
  status_.stage_no = feedback->stage_no;
  status_.stage_name = feedback->stage_name;
  status_.progress = feedback->progress;
  status_.fwd = feedback->fwd;
  status_.lat = feedback->lat;
  status_.dyaw_deg = feedback->dyaw_deg;
  status_.elapsed_s = feedback->elapsed_s;
}

void MissionBridge::onResult(
  uint64_t gen, rclcpp_action::ResultCode code,
  const std::shared_ptr<Result> & result)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (gen != gen_) {
    return;
  }
  status_.state = MissionState::Terminated;
  status_.terminal_confirmed = true;
  status_.finished_at_ms = wallNowMs();
  cancel_sent_ = false;
  status_.success =
    (code == rclcpp_action::ResultCode::SUCCEEDED) && result && result->success;
  if (result) {
    status_.summary = result->summary;
  }
  if (!status_.success) {
    if (code == rclcpp_action::ResultCode::CANCELED) {
      if (status_.summary.empty()) {
        status_.summary = "canceled";
      }
    } else if (status_.error.empty()) {
      status_.error = status_.summary.empty() ? "action aborted" : status_.summary;
    }
  }
}

void MissionBridge::onCancelResponse(
  uint64_t gen, const CancelResponse::SharedPtr & response)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (gen != gen_ || status_.state != MissionState::CancelRequested) {
    return;
  }
  if (response && response->return_code == kCancelOk) {
    status_.cancel_accepted = true;
  } else if (!status_.terminal_confirmed) {
    // 服务端拒绝取消：任务继续跑，状态回到 running，绝不假装已取消。
    status_.state = MissionState::Running;
    status_.cancel_requested = false;
    status_.cancel_accepted = false;
    status_.error = "Action 服务端拒绝了取消请求";
    cancel_sent_ = false;
  }
}

void MissionBridge::sendCancel(const GoalHandle::SharedPtr & handle, uint64_t gen)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (gen != gen_ || status_.state != MissionState::CancelRequested) {
      return;
    }
    if (cancel_sent_) {
      return;
    }
    cancel_sent_ = true;
  }

  try {
    (void)action_client_->async_cancel_goal(
      handle,
      [this, gen](CancelResponse::SharedPtr response) {
        this->onCancelResponse(gen, response);
      });
  } catch (const std::exception & e) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (gen == gen_ && !status_.terminal_confirmed) {
      status_.state = MissionState::CancelUnconfirmed;
      status_.error = std::string("取消请求发送失败: ") + e.what();
      cancel_sent_ = false;
    }
  }
}

void MissionBridge::watchdogLoop()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (!stop_) {
    stop_cv_.wait_for(
      lock, std::chrono::milliseconds(50), [this]() {return stop_;});
    if (stop_) {
      break;
    }

    const double now = monotonicSeconds();
    GoalHandle::SharedPtr gh;
    uint64_t gen = 0;
    bool need_send = false;

    if (status_.state == MissionState::Starting &&
      now - start_s_ > goal_response_timeout_s_)
    {
      status_.state = MissionState::Terminated;
      status_.terminal_confirmed = false;
      status_.error = "等待 Action 目标响应超时";
      status_.finished_at_ms = wallNowMs();
    }

    if (status_.state == MissionState::Running &&
      run_timeout_s_ > 0.0 && run_started_s_ > 0.0 &&
      now - run_started_s_ > run_timeout_s_)
    {
      status_.cancel_requested = true;
      status_.state = MissionState::CancelRequested;
      cancel_requested_s_ = now;
      cancel_sent_ = false;
      status_.error = "任务运行超时，已发起取消";
    }

    if (status_.state == MissionState::CancelRequested) {
      if (now - cancel_requested_s_ > cancel_timeout_s_) {
        status_.state = MissionState::CancelUnconfirmed;
        status_.error = "取消请求已发出，但未在超时内确认终态";
      } else if (goal_handle_ && !cancel_sent_) {
        gh = goal_handle_;
        gen = gen_;
        need_send = true;
      }
    }

    if (need_send && gh) {
      lock.unlock();
      sendCancel(gh, gen);
      lock.lock();
    }
  }
}

}  // namespace car_host