#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "car_host/action/run_mission.hpp"
#include "car_host/srv/submit_cmd.hpp"
#include "car_host/srv/record_run.hpp"
#include "car_host/mission_math.hpp"
#include "car_host/mission_plan.hpp"

// car_mission（M1）：六段验收序列（S1~S6）的 ROS 2 Action 服务端。
//
// 按设计文档的 Action 三条硬规则实现：
//   1. handle_accepted 只入队 + notify，绝不同步执行；执行体在独立 worker 线程里跑。
//   2. 所有退出路径（成功/超时/fault/取消/异常）统一走 finishGoal()，且只走一次终态。
//   3. 取消不是“喊一声就完事”：worker 在 <=1 拍内察觉 is_canceling()，先收回令牌让网关
//      下一拍零速，再调用 canceled() 终态；进程崩溃时还有网关租约 + 固件 300ms 看门狗兜底。
//
// 控制链路：mission 只通过 /car_gateway/submit_cmd 以 20Hz 提交 source="mission" 的指令，
// 不直接发 /cmd_vel；阶段结束/取消通过 /car_gateway/revoke 立即收回令牌。
namespace
{

double steadyNow()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

void sleepMs(int ms)
{
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

double yawFromQuaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

int64_t wallNowMs()
{
  using clock = std::chrono::system_clock;
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    clock::now().time_since_epoch()).count();
}

}  // namespace

class CarMissionNode : public rclcpp::Node
{
public:
  using RunMission = car_host::action::RunMission;
  using GoalHandle = rclcpp_action::ServerGoalHandle<RunMission>;
  using SubmitCmd = car_host::srv::SubmitCmd;
  using Trigger = std_srvs::srv::Trigger;
  using RecordRun = car_host::srv::RecordRun;

  CarMissionNode()
  : rclcpp::Node("car_mission")
  {
    cmd_period_s_ = declare_parameter<double>("cmd_period_s", 0.05);
    cmd_lease_s_ = declare_parameter<double>("cmd_lease_s", 0.30);
    settle_s_ = declare_parameter<double>("settle_s", 0.6);
    turn_lead_s_ = declare_parameter<double>("turn_lead_s", 0.18);
    odom_timeout_s_ = declare_parameter<double>("odom_timeout_s", 0.5);
    feedback_period_s_ = declare_parameter<double>("feedback_period_s", 0.10);
    prime_origin_ = declare_parameter<bool>("prime_origin", true);
    prime_s_ = declare_parameter<double>("prime_s", 0.12);
    prime_settle_s_ = declare_parameter<double>("prime_settle_s", 0.25);
    const std::string submit_service =
      declare_parameter<std::string>("submit_service", "/car_gateway/submit_cmd");
    const std::string revoke_service =
      declare_parameter<std::string>("revoke_service", "/car_gateway/revoke");
    record_enabled_ = declare_parameter<bool>("record_enabled", true);
    const std::string record_service =
      declare_parameter<std::string>("record_service", "/car_recorder/record_run");
    record_timeout_s_ = declare_parameter<double>("record_timeout_s", 0.3);

    // 参数防呆，避免 0/负周期把线程打空转
    if (cmd_period_s_ < 0.02) {cmd_period_s_ = 0.02;}
    if (cmd_period_s_ > 0.2) {cmd_period_s_ = 0.2;}
    if (cmd_lease_s_ < 0.1) {cmd_lease_s_ = 0.1;}
    if (cmd_lease_s_ > 1.0) {cmd_lease_s_ = 1.0;}
    if (settle_s_ < 0.0) {settle_s_ = 0.0;}
    if (turn_lead_s_ < 0.0) {turn_lead_s_ = 0.0;}
    if (odom_timeout_s_ < 0.1) {odom_timeout_s_ = 0.1;}
    if (feedback_period_s_ < 0.02) {feedback_period_s_ = 0.02;}
    if (prime_s_ < 0.0) {prime_s_ = 0.0;}
    if (prime_settle_s_ < 0.0) {prime_settle_s_ = 0.0;}
    if (record_timeout_s_ < 0.05) {record_timeout_s_ = 0.05;}
    if (record_timeout_s_ > 1.0) {record_timeout_s_ = 1.0;}
    if (record_service.empty()) {
      record_enabled_ = false;
    }

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {onOdom(*msg);});
    status_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/status", qos,
      [this](const std_msgs::msg::Int32::SharedPtr msg) {onStatus(*msg);});

    submit_cli_ = create_client<SubmitCmd>(submit_service);
    revoke_cli_ = create_client<Trigger>(revoke_service);
    if (record_enabled_) {
      record_cli_ = create_client<RecordRun>(record_service);
    }

    action_server_ = rclcpp_action::create_server<RunMission>(
      this, "run_mission",
      std::bind(&CarMissionNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&CarMissionNode::handleCancel, this, std::placeholders::_1),
      std::bind(&CarMissionNode::handleAccepted, this, std::placeholders::_1));

    worker_ = std::thread(&CarMissionNode::workerLoop, this);

    RCLCPP_INFO(
      get_logger(),
      "car_mission started: action=/run_mission submit=%s revoke=%s "
      "settle=%.2fs turn_lead=%.2fs cmd_period=%.0fms lease=%.2fs prime=%d "
      "record=%s(%s)",
      submit_service.c_str(), revoke_service.c_str(), settle_s_, turn_lead_s_,
      cmd_period_s_ * 1000.0, cmd_lease_s_, prime_origin_ ? 1 : 0,
      record_enabled_ ? record_service.c_str() : "off",
      record_enabled_ ? "on" : "off");
  }

  ~CarMissionNode() override
  {
    stopWorker();
  }

  // 供 main 在 rclcpp::shutdown() 之前调用：让 worker 尽快退出并 join
  void stopWorker()
  {
    bool expected = false;
    if (stop_worker_.compare_exchange_strong(expected, true)) {
      queue_cv_.notify_all();
    }
    if (worker_.joinable() && worker_.get_id() != std::this_thread::get_id()) {
      worker_.join();
    }
  }

private:
  enum class Terminal
  {
    Succeed,
    Abort,
    Canceled
  };

  struct OdomSnapshot
  {
    car_host::Pose2D pose;
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
    double rx_s = 0.0;
    bool valid = false;
  };

  // ---------------- Action 回调（全部跑在 executor 线程，必须短） ----------------
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const RunMission::Goal> goal)
  {
    (void)uuid;
    if (!std::isfinite(goal->dist_m) || !std::isfinite(goal->scale)) {
      RCLCPP_WARN(get_logger(), "[Action] 拒绝目标：dist_m/scale 含非有限值");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->repeats > car_host::kMaxRepeats) {
      RCLCPP_WARN(
        get_logger(), "[Action] 拒绝目标：repeats=%d 超过上限 %d",
        goal->repeats, car_host::kMaxRepeats);
      return rclcpp_action::GoalResponse::REJECT;
    }
    const auto gp = car_host::normalizeGoal(goal->repeats, goal->dist_m, goal->scale);
    RCLCPP_INFO(
      get_logger(), "[Action] 接受目标：repeats=%d(归一后 %d) dist=%.2fm scale=%.2f",
      goal->repeats, gp.repeats, gp.dist_m, gp.scale);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle> goal_handle)
  {
    (void)goal_handle;
    RCLCPP_INFO(get_logger(), "[Action] 收到取消请求 → 接受，交由执行线程停车并置 canceled");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    // 硬规则 1：这里只入队 + notify，绝不同步跑任务体
    size_t qsize = 0;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      goal_queue_.push_back(goal_handle);
      qsize = goal_queue_.size();
    }
    queue_cv_.notify_one();
    RCLCPP_INFO(get_logger(), "[Action] 目标已入队（队列长度=%zu）", qsize);
  }

  // ---------------- 订阅回调 ----------------
  void onOdom(const nav_msgs::msg::Odometry & msg)
  {
    OdomSnapshot s;
    s.pose.x = msg.pose.pose.position.x;
    s.pose.y = msg.pose.pose.position.y;
    const auto & q = msg.pose.pose.orientation;
    s.pose.yaw = yawFromQuaternion(q.x, q.y, q.z, q.w);
    s.vx = msg.twist.twist.linear.x;
    s.vy = msg.twist.twist.linear.y;
    s.wz = msg.twist.twist.angular.z;
    s.rx_s = steadyNow();
    s.valid = true;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      odom_ = s;
    }
  }

  void onStatus(const std_msgs::msg::Int32 & msg)
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    status_seen_ = true;
    if ((msg.data & 2) != 0) {
      fault_latched_ = true;
    }
  }

  OdomSnapshot latestOdom()
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    return odom_;
  }

  bool odomFresh(double now_s)
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    return odom_.valid && (now_s - odom_.rx_s) <= odom_timeout_s_;
  }

  bool statusSeen()
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return status_seen_;
  }

  bool faultLatched()
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return fault_latched_;
  }

  // ---------------- worker 线程 ----------------
  void workerLoop()
  {
    for (;;) {
      std::shared_ptr<GoalHandle> gh;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait(
          lock, [this]() {return stop_worker_.load() || !goal_queue_.empty();});
        if (stop_worker_.load()) {
          break;
        }
        if (goal_queue_.empty()) {
          continue;
        }
        gh = goal_queue_.front();
        goal_queue_.pop_front();
      }
      executeGoal(gh);
    }
  }

  bool externalStopRequested() const
  {
    return stop_worker_.load() || !rclcpp::ok();
  }

  void executeGoal(const std::shared_ptr<GoalHandle> & gh)
  {
    const auto goal = gh->get_goal();
    const auto gp = car_host::normalizeGoal(goal->repeats, goal->dist_m, goal->scale);
    auto result = std::make_shared<RunMission::Result>();
    result->success = false;
    std::vector<car_host::StageResult> stage_results;
    const int64_t started_ms = wallNowMs();

    RCLCPP_INFO(
      get_logger(), "[Action] 开始执行：repeats=%d dist=%.2fm scale=%.2f",
      gp.repeats, gp.dist_m, gp.scale);

    if (gh->is_canceling()) {
      result->summary = "canceled before start";
      finishGoal(gh, Terminal::Canceled, result, gp, stage_results, started_ms);
      return;
    }

    bool token_held = false;
    Terminal term = Terminal::Abort;
    try {
      term = runMission(gh, gp, token_held, result, stage_results);
    } catch (const std::exception & e) {
      term = Terminal::Abort;
      result->success = false;
      result->summary = std::string("aborted by exception: ") + e.what();
    } catch (...) {
      term = Terminal::Abort;
      result->success = false;
      result->summary = "aborted by unknown exception";
    }

    // 硬规则 2 的配套：任何退出路径都先把车停下（只收回 mission 自己持有的令牌）
    if (token_held) {
      revokeToken();
      token_held = false;
    }
    finishGoal(gh, term, result, gp, stage_results, started_ms);
  }

  // 唯一终态出口：executeGoal 只调用一次；所有分支都经这里 succeed/abort/canceled。
  // 终态前在 worker 线程里同步提交 recorder（最多 record_timeout_s），不占用 executor 线程。
  void finishGoal(
    const std::shared_ptr<GoalHandle> & gh, Terminal term,
    const std::shared_ptr<RunMission::Result> & result,
    const car_host::GoalParams & gp,
    const std::vector<car_host::StageResult> & stage_results,
    int64_t started_ms)
  {
    const Terminal effective = gh->is_canceling() ? Terminal::Canceled : term;
    if (effective == Terminal::Canceled) {
      result->success = false;
      if (result->summary.empty()) {
        result->summary = "canceled";
      }
    } else if (effective == Terminal::Succeed) {
      result->success = true;
    } else {
      result->success = false;
    }

    const char * status = effective == Terminal::Succeed ? "succeeded" :
      (effective == Terminal::Canceled ? "canceled" : "aborted");
    persistRun(gp, status, result->summary, stage_results, started_ms, wallNowMs());

    if (effective == Terminal::Canceled) {
      RCLCPP_INFO(get_logger(), "[Action] 终态 = canceled");
      gh->canceled(result);
    } else if (effective == Terminal::Succeed) {
      RCLCPP_INFO(get_logger(), "[Action] 终态 = succeeded");
      gh->succeed(result);
    } else {
      RCLCPP_WARN(get_logger(), "[Action] 终态 = aborted (%s)", result->summary.c_str());
      gh->abort(result);
    }
  }

  // ReadOnly? 不是：向 recorder 提交整轮结果，等事务提交 ACK。
  // 仅由 worker 线程调用（executeGoal/finishGoal 均在 worker）；recorder 不在/超时只告警。
  void persistRun(
    const car_host::GoalParams & gp, const std::string & status,
    const std::string & summary,
    const std::vector<car_host::StageResult> & stage_results,
    int64_t started_ms, int64_t finished_ms)
  {
    if (!record_enabled_ || !record_cli_) {
      return;
    }
    if (!record_cli_->service_is_ready()) {
      RCLCPP_WARN(
        get_logger(), "[Recorder] 服务未就绪，跳过落库（status=%s）", status.c_str());
      return;
    }
    auto req = std::make_shared<RecordRun::Request>();
    req->repeats = gp.repeats;
    req->dist_m = gp.dist_m;
    req->scale = gp.scale;
    req->status = status;
    req->summary = summary;
    req->started_at_ms = started_ms;
    req->finished_at_ms = finished_ms;
    req->stages.reserve(stage_results.size());
    for (const auto & sr : stage_results) {
      car_host::msg::StageResult msg;
      msg.run_idx = sr.run_idx;
      msg.stage_no = sr.stage_no;
      msg.name = sr.name;
      msg.target_desc = sr.target_desc;
      msg.actual_desc = sr.actual_desc;
      msg.target_value = sr.target_value;
      msg.actual_value = sr.actual_value;
      msg.unit = sr.unit;
      msg.elapsed_s = sr.elapsed_s;
      msg.end_x = sr.end_pose.x;
      msg.end_y = sr.end_pose.y;
      msg.end_yaw_deg = sr.end_pose.yaw * 180.0 / car_host::kPi;
      msg.ok = sr.ok;
      msg.aborted = sr.aborted;
      req->stages.push_back(std::move(msg));
    }
    auto future = record_cli_->async_send_request(req);
    const auto wait_ms = std::chrono::milliseconds(
      static_cast<int>(record_timeout_s_ * 1000.0));
    if (future.wait_for(wait_ms) != std::future_status::ready) {
      RCLCPP_WARN(
        get_logger(), "[Recorder] 落库等待超时(%dms)，继续任务终态 status=%s",
        static_cast<int>(wait_ms.count()), status.c_str());
      return;
    }
    std::shared_ptr<RecordRun::Response> res;
    try {
      res = future.get();
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "[Recorder] 落库请求异常：%s", e.what());
      return;
    }
    if (!res) {
      RCLCPP_WARN(get_logger(), "[Recorder] 收到空响应，跳过落库");
      return;
    }
    if (res->ok) {
      RCLCPP_INFO(
        get_logger(), "[Recorder] 已落库：run_id=%lld status=%s stages=%zu",
        static_cast<long long>(res->run_id), status.c_str(), req->stages.size());
    } else {
      RCLCPP_WARN(
        get_logger(), "[Recorder] 落库失败：%s（不阻塞任务终态）", res->message.c_str());
    }
  }

  bool waitReady(const std::shared_ptr<GoalHandle> & gh, double timeout_s)
  {
    const double t0 = steadyNow();
    while (steadyNow() - t0 < timeout_s) {
      if (gh->is_canceling() || externalStopRequested()) {
        return false;
      }
      const double now = steadyNow();
      if (statusSeen() && odomFresh(now) &&
        submit_cli_->service_is_ready() && revoke_cli_->service_is_ready())
      {
        return true;
      }
      sleepMs(20);
    }
    return false;
  }

  bool submitCommand(
    double vx, double vy, double wz, bool & token_held, std::string & err)
  {
    if (!submit_cli_->service_is_ready()) {
      err = "submit_cmd service not ready";
      return false;
    }
    auto req = std::make_shared<SubmitCmd::Request>();
    req->source = "mission";
    req->vx = vx;
    req->vy = vy;
    req->wz = wz;
    req->lease_s = cmd_lease_s_;
    auto future = submit_cli_->async_send_request(req);
    if (future.wait_for(std::chrono::milliseconds(120)) != std::future_status::ready) {
      err = "submit_cmd response timeout";
      return false;
    }
    std::shared_ptr<SubmitCmd::Response> res;
    try {
      res = future.get();
    } catch (const std::exception & e) {
      err = std::string("submit_cmd exception: ") + e.what();
      return false;
    }
    if (!res) {
      err = "empty submit_cmd response";
      return false;
    }
    if (!res->accepted) {
      err = res->reason;
      return false;
    }
    token_held = true;
    return true;
  }

  void revokeToken()
  {
    if (!revoke_cli_->service_is_ready()) {
      return;
    }
    auto req = std::make_shared<Trigger::Request>();
    auto future = revoke_cli_->async_send_request(req);
    if (future.wait_for(std::chrono::milliseconds(150)) != std::future_status::ready) {
      return;
    }
    try {
      (void)future.get();
    } catch (...) {
      // 退出路径上不再抛异常，租约到期后网关/固件还有两层兜底
    }
  }

  void releaseToken(bool & token_held)
  {
    if (!token_held) {
      return;
    }
    revokeToken();
    token_held = false;
  }

  Terminal primeOrigin(
    const std::shared_ptr<GoalHandle> & gh, double scale, bool & token_held, std::string & err)
  {
    // 固件在第一条非零 cmd_vel 时把当前车头定为 0° 并清零 odom。
    // 这里先轻推 0.02 m/s 约 0.12s（≈2.4mm）触发原点重置，再收回令牌停稳；
    // 之后各阶段都以自己的起始位姿做增量，不受之前位姿/旧原点影响。
    const double vx = 0.02 * scale;
    const double t0 = steadyNow();
    while (steadyNow() - t0 < prime_s_) {
      if (gh->is_canceling()) {err = "canceled"; return Terminal::Canceled;}
      if (externalStopRequested()) {err = "shutdown"; return Terminal::Abort;}
      if (faultLatched()) {err = "fault latched during origin alignment"; return Terminal::Abort;}
      std::string e;
      if (!submitCommand(vx, 0.0, 0.0, token_held, e)) {
        err = "origin alignment cmd rejected: " + e;
        return Terminal::Abort;
      }
      sleepMs(50);
    }
    releaseToken(token_held);

    const double end = steadyNow() + prime_settle_s_;
    while (steadyNow() < end) {
      if (gh->is_canceling()) {err = "canceled"; return Terminal::Canceled;}
      if (externalStopRequested()) {err = "shutdown"; return Terminal::Abort;}
      if (faultLatched()) {err = "fault latched during origin alignment"; return Terminal::Abort;}
      sleepMs(25);
    }
    RCLCPP_INFO(
      get_logger(), "[Action] 原点对齐完成：轻推 %.2fs @ vx=%.3f m/s 后停稳 %.2fs",
      prime_s_, vx, prime_settle_s_);
    return Terminal::Succeed;
  }

  Terminal runMission(
    const std::shared_ptr<GoalHandle> & gh, const car_host::GoalParams & gp,
    bool & token_held, const std::shared_ptr<RunMission::Result> & result,
    std::vector<car_host::StageResult> & stage_results)
  {
    if (faultLatched()) {
      result->summary = "aborted: fault latched before start";
      return Terminal::Abort;
    }
    if (!waitReady(gh, 5.0)) {
      if (gh->is_canceling()) {
        result->summary = "canceled before start";
        return Terminal::Canceled;
      }
      if (externalStopRequested()) {
        result->summary = "aborted: shutdown";
        return Terminal::Abort;
      }
      result->summary = "aborted: gateway services / odom / status not ready within 5s";
      return Terminal::Abort;
    }
    if (faultLatched()) {
      result->summary = "aborted: fault latched before start";
      return Terminal::Abort;
    }

    if (prime_origin_) {
      std::string err;
      const Terminal pt = primeOrigin(gh, gp.scale, token_held, err);
      if (pt != Terminal::Succeed) {
        result->summary = (pt == Terminal::Canceled) ? "canceled during origin alignment" :
          ("aborted: " + err);
        return pt;
      }
    }

    const auto stages = car_host::makeStages(gp);
    std::string all;
    for (int run_idx = 1; run_idx <= gp.repeats; ++run_idx) {
      if (gh->is_canceling()) {
        all += "CANCELED\n";
        result->summary = all;
        return Terminal::Canceled;
      }
      if (externalStopRequested()) {
        all += "ABORTED: shutdown\n";
        result->summary = all;
        return Terminal::Abort;
      }
      if (faultLatched()) {
        all += "ABORTED: fault latched before run\n";
        result->summary = all;
        return Terminal::Abort;
      }

      all += car_host::formatSummaryHeader(run_idx, gp.repeats);
      for (const auto & st : stages) {
        car_host::StageResult sr;
        std::string err;
        const Terminal t = runStage(gh, st, gp, run_idx, token_held, sr, err);
        if (t == Terminal::Canceled) {
          all += "CANCELED: " + err + "\n";
          result->summary = all;
          return t;
        }
        if (t != Terminal::Succeed) {
          all += "ABORTED: " + err + "\n";
          result->summary = all;
          return t;
        }
        all += car_host::formatStageRow(sr);
        stage_results.push_back(sr);
        RCLCPP_INFO(
          get_logger(), "[Run %d/%d] %s 完成：%s，用时 %.2fs，终点 (%+.3f, %+.3f, %+.2f°)",
          run_idx, gp.repeats, sr.name.c_str(), sr.actual_desc.c_str(), sr.elapsed_s,
          sr.end_pose.x, sr.end_pose.y, sr.end_pose.yaw * 180.0 / car_host::kPi);
      }

      const auto snap = latestOdom();
      all += car_host::formatFinalPose(snap.pose);
      RCLCPP_INFO(
        get_logger(), "[Run %d/%d] 最终位姿：x=%+.3f y=%+.3f yaw=%+.2f°",
        run_idx, gp.repeats, snap.pose.x, snap.pose.y, snap.pose.yaw * 180.0 / car_host::kPi);

      if (run_idx < gp.repeats) {
        const double rest_end = steadyNow() + 0.5;
        while (steadyNow() < rest_end) {
          if (gh->is_canceling()) {
            all += "CANCELED\n";
            result->summary = all;
            return Terminal::Canceled;
          }
          if (externalStopRequested()) {
            all += "ABORTED: shutdown\n";
            result->summary = all;
            return Terminal::Abort;
          }
          if (faultLatched()) {
            all += "ABORTED: fault latched between runs\n";
            result->summary = all;
            return Terminal::Abort;
          }
          sleepMs(25);
        }
      }
    }

    result->summary = all;
    return Terminal::Succeed;
  }

  Terminal runStage(
    const std::shared_ptr<GoalHandle> & gh, const car_host::StageSpec & st,
    const car_host::GoalParams & gp, int run_idx, bool & token_held,
    car_host::StageResult & sr, std::string & err)
  {
    // 每段开始前确认 odom 新鲜
    const double wait0 = steadyNow();
    while (!odomFresh(steadyNow())) {
      if (gh->is_canceling()) {err = st.name + " canceled"; return Terminal::Canceled;}
      if (externalStopRequested()) {err = "shutdown"; return Terminal::Abort;}
      if (faultLatched()) {err = st.name + ": fault latched"; return Terminal::Abort;}
      if (steadyNow() - wait0 > 1.5) {
        err = st.name + ": odom stale at stage start";
        return Terminal::Abort;
      }
      sleepMs(20);
    }

    OdomSnapshot snap = latestOdom();
    car_host::Pose2D last = snap.pose;
    car_host::StageProgress acc;
    const double stage_t0 = steadyNow();
    double next_tick = stage_t0;
    double last_fb = -1e9;
    bool reached = false;
    const double lead =
      (st.kind == car_host::StageKind::Turn ||
      st.kind == car_host::StageKind::TurnRight) ? turn_lead_s_ : 0.0;

    auto publishFb = [&](double elapsed_s) {
        if (gh->is_canceling()) {
          return;
        }
        auto fb = std::make_shared<RunMission::Feedback>();
        fb->run_idx = run_idx;
        fb->repeats = gp.repeats;
        fb->stage_no = st.stage_no;
        fb->stage_name = st.name;
        fb->progress = car_host::measuredTowardTarget(st.kind, acc);
        fb->fwd = acc.fwd;
        fb->lat = acc.lat;
        fb->dyaw_deg = acc.dyaw * 180.0 / car_host::kPi;
        fb->elapsed_s = elapsed_s;
        gh->publish_feedback(fb);
      };

    while (!reached) {
      const double now = steadyNow();
      if (gh->is_canceling()) {
        err = st.name + " canceled";
        return Terminal::Canceled;
      }
      if (externalStopRequested()) {
        err = "shutdown";
        return Terminal::Abort;
      }
      if (faultLatched()) {
        err = st.name + ": fault latched";
        return Terminal::Abort;
      }

      snap = latestOdom();
      if (!snap.valid || (now - snap.rx_s) > odom_timeout_s_) {
        err = st.name + ": odom stale during stage";
        return Terminal::Abort;
      }
      car_host::integratePoseStep(acc, last, snap.pose);

      const double elapsed = now - stage_t0;
      if (car_host::stageReached(st.kind, acc, st.target, snap.wz, lead)) {
        reached = true;
        break;
      }
      if (elapsed > st.timeout_s) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "%.2fs", elapsed);
        err = st.name + ": timeout after " + std::string(buf) + " (target " + st.target_desc + ")";
        return Terminal::Abort;
      }

      std::string sub_err;
      if (!submitCommand(st.vx, st.vy, st.wz, token_held, sub_err)) {
        err = st.name + ": cmd rejected: " + sub_err;
        return Terminal::Abort;
      }

      if (last_fb < 0.0 || elapsed - last_fb >= feedback_period_s_) {
        publishFb(elapsed);
        last_fb = elapsed;
      }

      next_tick += cmd_period_s_;
      const double after = steadyNow();
      if (next_tick < after) {
        next_tick = after;
      }
      const double sleep_s = next_tick - after;
      if (sleep_s > 0.0) {
        std::this_thread::sleep_for(std::chrono::duration<double>(sleep_s));
      }
    }

    // 到点立刻收令牌 → 网关下一拍零速；随后停稳窗口继续积分，
    // 让上报的实测值包含减速尾（与 Python motion_test 口径一致）。
    releaseToken(token_held);
    const double settle_end = steadyNow() + settle_s_;
    while (steadyNow() < settle_end) {
      if (gh->is_canceling()) {
        err = st.name + " canceled during settle";
        return Terminal::Canceled;
      }
      if (externalStopRequested()) {
        err = "shutdown";
        return Terminal::Abort;
      }
      if (faultLatched()) {
        err = st.name + ": fault latched during settle";
        return Terminal::Abort;
      }
      sleepMs(25);
      snap = latestOdom();
      if (snap.valid && (steadyNow() - snap.rx_s) <= odom_timeout_s_) {
        car_host::integratePoseStep(acc, last, snap.pose);
      }
    }
    snap = latestOdom();
    if (snap.valid && (steadyNow() - snap.rx_s) <= odom_timeout_s_) {
      car_host::integratePoseStep(acc, last, snap.pose);
    }

    const double total_elapsed = steadyNow() - stage_t0;
    sr.run_idx = run_idx;
    sr.stage_no = st.stage_no;
    sr.name = st.name;
    sr.target_desc = st.target_desc;
    sr.actual_desc = car_host::formatActual(st.kind, acc);
    sr.target_value = st.target;
    sr.actual_value = car_host::measuredTowardTarget(st.kind, acc);
    sr.unit = (st.kind == car_host::StageKind::Turn ||
      st.kind == car_host::StageKind::TurnRight) ? "rad" : "m";
    sr.elapsed_s = total_elapsed;
    sr.end_pose = last;
    sr.ok = true;
    sr.aborted = false;
    publishFb(total_elapsed);
    return Terminal::Succeed;
  }

  // ---------------- 参数与成员 ----------------
  double cmd_period_s_ = 0.05;
  double cmd_lease_s_ = 0.30;
  double settle_s_ = 0.6;
  double turn_lead_s_ = 0.18;
  double odom_timeout_s_ = 0.5;
  double feedback_period_s_ = 0.10;
  bool prime_origin_ = true;
  double prime_s_ = 0.12;
  double prime_settle_s_ = 0.25;
  bool record_enabled_ = true;
  double record_timeout_s_ = 0.3;

  std::mutex odom_mutex_;
  OdomSnapshot odom_{};
  std::mutex status_mutex_;
  bool status_seen_ = false;
  bool fault_latched_ = false;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<std::shared_ptr<GoalHandle>> goal_queue_;
  std::atomic<bool> stop_worker_{false};
  std::thread worker_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr status_sub_;
  rclcpp::Client<SubmitCmd>::SharedPtr submit_cli_;
  rclcpp::Client<Trigger>::SharedPtr revoke_cli_;
  rclcpp::Client<RecordRun>::SharedPtr record_cli_;
  rclcpp_action::Server<RunMission>::SharedPtr action_server_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CarMissionNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  node->stopWorker();
  rclcpp::shutdown();
  return 0;
}