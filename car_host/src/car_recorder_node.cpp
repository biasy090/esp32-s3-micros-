#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"

#include "car_host/srv/record_run.hpp"
#include "car_host/recorder_db.hpp"
#include "car_host/snapshot_ring.hpp"

// car_recorder（M2）：只读订阅遥测 + 接收 mission 的整轮结果，落本地 SQLite。
//
// 设计要点：
//   - ROS 回调只做拷贝/入队，绝不直接碰 SQLite；
//   - 唯一写线程独占写连接，每 batch_ms 做一次批量事务；
//   - PRAGMA: WAL + synchronous=NORMAL + wal_autocheckpoint=0 + temp_store=MEMORY；
//   - 运行中按 WAL 大小手动 PASSIVE checkpoint，正常退出时 TRUNCATE 收尾；
//   - 30s 10Hz 快照环供故障黑匣子；odom 断流需连续 2 次检查超时才触发。
namespace
{

double steadyNow()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

double yawFromQuaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

std::string expandHome(const std::string & path)
{
  if (!path.empty() && path[0] == '~') {
    const char * home = std::getenv("HOME");
    if (home != nullptr) {
      return std::string(home) + path.substr(1);
    }
  }
  return path;
}

}  // namespace

class CarRecorderNode : public rclcpp::Node
{
public:
  using RecordRun = car_host::srv::RecordRun;

  CarRecorderNode()
  : rclcpp::Node("car_recorder")
  {
    const std::string db_path_param =
      declare_parameter<std::string>("db_path", "~/esp32_ros/data/car.db");
    db_path_ = expandHome(db_path_param);
    sample_hz_ = declare_parameter<double>("sample_hz", 10.0);
    ring_seconds_ = declare_parameter<double>("ring_seconds", 30.0);
    batch_ms_ = declare_parameter<int>("batch_ms", 100);
    wal_checkpoint_bytes_ =
      declare_parameter<int64_t>("wal_checkpoint_bytes", 8LL * 1024LL * 1024LL);
    cache_size_kb_ = declare_parameter<int>("cache_size_kb", 8000);
    busy_timeout_ms_ = declare_parameter<int>("busy_timeout_ms", 5000);
    odom_stale_ms_ = declare_parameter<int>("odom_stale_ms", 300);
    stale_confirm_count_ = declare_parameter<int>("stale_confirm_count", 2);
    stale_rearm_s_ = declare_parameter<double>("stale_rearm_s", 1.0);
    record_wait_ms_ = declare_parameter<int>("record_wait_ms", 250);
    queue_max_ = declare_parameter<int>("queue_max", 1024);
    const std::string service_name =
      declare_parameter<std::string>("record_service", "/car_recorder/record_run");

    if (sample_hz_ < 1.0) {sample_hz_ = 1.0;}
    if (sample_hz_ > 50.0) {sample_hz_ = 50.0;}
    if (ring_seconds_ < 5.0) {ring_seconds_ = 5.0;}
    if (ring_seconds_ > 120.0) {ring_seconds_ = 120.0;}
    if (batch_ms_ < 10) {batch_ms_ = 10;}
    if (batch_ms_ > 1000) {batch_ms_ = 1000;}
    if (cache_size_kb_ < 512) {cache_size_kb_ = 512;}
    if (cache_size_kb_ > 65536) {cache_size_kb_ = 65536;}
    if (busy_timeout_ms_ < 100) {busy_timeout_ms_ = 100;}
    if (odom_stale_ms_ < 100) {odom_stale_ms_ = 100;}
    if (stale_confirm_count_ < 1) {stale_confirm_count_ = 1;}
    if (stale_rearm_s_ < 0.0) {stale_rearm_s_ = 0.0;}
    if (record_wait_ms_ < 50) {record_wait_ms_ = 50;}
    if (record_wait_ms_ > 500) {record_wait_ms_ = 500;}
    if (queue_max_ < 16) {queue_max_ = 16;}

    const std::size_t ring_cap = static_cast<std::size_t>(
      std::llround(sample_hz_ * ring_seconds_));
    ring_ = std::make_unique<car_host::SnapshotRing>(ring_cap);

    sub_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    srv_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = sub_group_;
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {onOdom(*msg);},
      sub_opts);
    status_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/status", qos,
      [this](const std_msgs::msg::Int32::SharedPtr msg) {onStatus(*msg);},
      sub_opts);
    volt_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/battery_voltage", qos,
      [this](const std_msgs::msg::Float32::SharedPtr msg) {onVoltage(*msg);},
      sub_opts);
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", qos,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {onCmd(*msg);},
      sub_opts);

    const auto period = std::chrono::duration<double>(1.0 / sample_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() {onTimer();}, sub_group_);

    record_srv_ = create_service<RecordRun>(
      service_name,
      [this](
        const std::shared_ptr<RecordRun::Request> req,
        std::shared_ptr<RecordRun::Response> res) {onRecordRun(req, res);},
      rmw_qos_profile_services_default, srv_group_);

    std::string err;
    db_ready_ = db_.open(db_path_, cache_size_kb_, busy_timeout_ms_, err);
    if (!db_ready_) {
      RCLCPP_ERROR(get_logger(), "SQLite 打开失败：%s", err.c_str());
    } else {
      writer_ = std::thread(&CarRecorderNode::writerLoop, this);
      RCLCPP_INFO(
        get_logger(),
        "car_recorder started: db=%s sample=%.1fHz ring=%.0fs(%zu条) batch=%dms "
        "wal_threshold=%lldB cache=%dKB stale=%dms/%d次 service=%s",
        db_path_.c_str(), sample_hz_, ring_seconds_, ring_->capacity(), batch_ms_,
        static_cast<long long>(wal_checkpoint_bytes_), cache_size_kb_,
        odom_stale_ms_, stale_confirm_count_, service_name.c_str());
    }
  }

  ~CarRecorderNode() override
  {
    shutdown();
  }

  void shutdown()
  {
    bool expected = false;
    if (stop_.compare_exchange_strong(expected, true)) {
      queue_cv_.notify_all();
    }
    if (writer_.joinable() && writer_.get_id() != std::this_thread::get_id()) {
      writer_.join();
    }
  }

private:
  enum class CmdType
  {
    Run,
    Event,
    Incident
  };

  struct CmdResult
  {
    bool ok = false;
    int64_t row_id = -1;
    std::string message;
  };

  struct WriteCmd
  {
    CmdType type = CmdType::Event;
    car_host::RunRecordInput run;
    car_host::EventRowInput event;
    car_host::IncidentInput incident;
    bool include_incident = false;
    std::shared_ptr<std::promise<CmdResult>> done;
  };

  struct TelemetryState
  {
    bool has_odom = false;
    double last_odom_rx_s = 0.0;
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

  // ---------------- 订阅回调（sub_group，短操作） ----------------
  void onOdom(const nav_msgs::msg::Odometry & msg)
  {
    const auto & q = msg.pose.pose.orientation;
    const double yaw_rad = yawFromQuaternion(q.x, q.y, q.z, q.w);
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.has_odom = true;
    state_.last_odom_rx_s = steadyNow();
    state_.x = msg.pose.pose.position.x;
    state_.y = msg.pose.pose.position.y;
    state_.yaw_deg = yaw_rad * 180.0 / 3.14159265358979323846;
    state_.vx = msg.twist.twist.linear.x;
    state_.vy = msg.twist.twist.linear.y;
    state_.wz = msg.twist.twist.angular.z;
  }

  void onVoltage(const std_msgs::msg::Float32 & msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.volt = msg.data;
  }

  void onCmd(const geometry_msgs::msg::Twist & msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.cmd_vx = msg.linear.x;
    state_.cmd_vy = msg.linear.y;
    state_.cmd_wz = msg.angular.z;
  }

  void onStatus(const std_msgs::msg::Int32 & msg)
  {
    const bool fault = (msg.data & 2) != 0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_.status = msg.data;
    }
    if (fault && !fault_event_latched_) {
      fault_event_latched_ = true;
      const std::string detail =
        "status bit1 fault latched, status=" + toHex(msg.data);
      enqueueEvent("WARN", "fault", detail, -1, false);
      enqueueIncident("fault", detail, -1, false);
      RCLCPP_WARN(
        get_logger(), "黑匣子触发：fault (%s)，快照 %zu 条",
        detail.c_str(), ring_->size());
    } else if (!fault && fault_event_latched_) {
      fault_event_latched_ = false;
      enqueueEvent("INFO", "fault_clear", "status bit1 cleared", -1, false);
    }
  }

  static std::string toHex(int v)
  {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "0x%x", static_cast<unsigned>(v));
    return std::string(buf);
  }

  // ---------------- 10Hz 采样 + odom 断流检测（sub_group） ----------------
  void onTimer()
  {
    TelemetryState st;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      st = state_;
    }
    const int64_t now_ms = car_host::wallNowMs();
    car_host::TelemetrySample sample;
    sample.t_ms = now_ms;
    sample.x = st.x;
    sample.y = st.y;
    sample.yaw_deg = st.yaw_deg;
    sample.vx = st.vx;
    sample.vy = st.vy;
    sample.wz = st.wz;
    sample.volt = st.volt;
    sample.status = st.status;
    sample.cmd_vx = st.cmd_vx;
    sample.cmd_vy = st.cmd_vy;
    sample.cmd_wz = st.cmd_wz;
    ring_->push(sample);

    if (!st.has_odom) {
      return;
    }
    const double now_s = steadyNow();
    const double stale_s = static_cast<double>(odom_stale_ms_) / 1000.0;
    const double age_s = now_s - st.last_odom_rx_s;
    if (age_s <= stale_s) {
      stale_streak_ = 0;
      if (!was_fresh_) {
        was_fresh_ = true;
        fresh_since_s_ = now_s;
      }
      if (stale_latched_ && (now_s - fresh_since_s_) >= stale_rearm_s_) {
        stale_latched_ = false;
        RCLCPP_INFO(get_logger(), "odom 恢复稳定 %.1fs，断流黑匣子重新布防", stale_rearm_s_);
      }
      return;
    }

    was_fresh_ = false;
    if (stale_latched_) {
      return;
    }
    ++stale_streak_;
    if (stale_streak_ >= stale_confirm_count_) {
      stale_latched_ = true;
      char buf[160];
      std::snprintf(
        buf, sizeof(buf),
        "no /odom for %.0f ms (threshold %d ms, confirm %d ticks)",
        age_s * 1000.0, odom_stale_ms_, stale_confirm_count_);
      const std::string detail(buf);
      enqueueEvent("WARN", "odom_stale", detail, -1, false);
      enqueueIncident("odom_stale", detail, -1, false);
      RCLCPP_WARN(
        get_logger(), "黑匣子触发：odom_stale (%s)，快照 %zu 条",
        detail.c_str(), ring_->size());
    }
  }

  void enqueueEvent(
    const std::string & level, const std::string & kind,
    const std::string & detail, int64_t run_id, bool has_run_id)
  {
    WriteCmd cmd;
    cmd.type = CmdType::Event;
    cmd.event.ts_ms = car_host::wallNowMs();
    cmd.event.run_id = run_id;
    cmd.event.has_run_id = has_run_id;
    cmd.event.level = level;
    cmd.event.kind = kind;
    cmd.event.detail = detail;
    pushCommand(std::move(cmd));
  }

  void enqueueIncident(
    const std::string & kind, const std::string & detail,
    int64_t run_id, bool has_run_id)
  {
    WriteCmd cmd;
    cmd.type = CmdType::Incident;
    cmd.incident.ts_ms = car_host::wallNowMs();
    cmd.incident.run_id = run_id;
    cmd.incident.has_run_id = has_run_id;
    cmd.incident.kind = kind;
    cmd.incident.detail = detail;
    cmd.incident.samples = ring_->snapshot();
    pushCommand(std::move(cmd));
  }

  bool pushCommand(WriteCmd && cmd)
  {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (static_cast<int>(queue_.size()) >= queue_max_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "写队列已满(%d)，丢弃一条待写入记录", queue_max_);
        if (cmd.done) {
          cmd.done->set_value(CmdResult{false, -1, "recorder queue full"});
        }
        return false;
      }
      queue_.push_back(std::move(cmd));
    }
    queue_cv_.notify_one();
    return true;
  }

  // ---------------- record_run 服务（srv_group，独立线程，不挡订阅） ----------------
  void onRecordRun(
    const std::shared_ptr<RecordRun::Request> req,
    const std::shared_ptr<RecordRun::Response> res)
  {
    if (!db_ready_) {
      res->ok = false;
      res->message = "recorder database not ready";
      return;
    }
    WriteCmd cmd;
    cmd.type = CmdType::Run;
    cmd.run.repeats = req->repeats;
    cmd.run.dist_m = req->dist_m;
    cmd.run.scale = req->scale;
    cmd.run.status = req->status;
    cmd.run.summary = req->summary;
    cmd.run.started_at_ms = req->started_at_ms;
    cmd.run.finished_at_ms = req->finished_at_ms;
    cmd.run.stages.reserve(req->stages.size());
    for (const auto & s : req->stages) {
      car_host::StageRow row;
      row.run_idx = s.run_idx;
      row.stage_no = s.stage_no;
      row.name = s.name;
      row.target_desc = s.target_desc;
      row.actual_desc = s.actual_desc;
      row.target_value = s.target_value;
      row.actual_value = s.actual_value;
      row.unit = s.unit;
      row.elapsed_s = s.elapsed_s;
      row.end_x = s.end_x;
      row.end_y = s.end_y;
      row.end_yaw_deg = s.end_yaw_deg;
      row.ok = s.ok;
      row.aborted = s.aborted;
      cmd.run.stages.push_back(std::move(row));
    }
    if (req->status != "succeeded") {
      // 失败/取消的任务同样保留黑匣子快照，随后和 runs/stages 同事务提交
      cmd.include_incident = true;
      cmd.incident.ts_ms = car_host::wallNowMs();
      cmd.incident.kind = "mission_" + req->status;
      cmd.incident.detail = "mission ended with status=" + req->status;
      cmd.incident.samples = ring_->snapshot();
    }
    cmd.done = std::make_shared<std::promise<CmdResult>>();
    auto fut = cmd.done->get_future();
    const bool queued = pushCommand(std::move(cmd));
    if (!queued) {
      res->ok = false;
      res->message = "recorder queue full";
      return;
    }
    if (fut.wait_for(std::chrono::milliseconds(record_wait_ms_)) !=
      std::future_status::ready)
    {
      res->ok = false;
      res->message = "recorder commit timeout";
      RCLCPP_WARN(get_logger(), "record_run 等待写线程超时(%dms)", record_wait_ms_);
      return;
    }
    CmdResult r;
    try {
      r = fut.get();
    } catch (const std::exception & e) {
      res->ok = false;
      res->message = std::string("recorder future exception: ") + e.what();
      return;
    }
    res->ok = r.ok;
    res->run_id = r.row_id;
    res->message = r.message;
    if (r.ok) {
      RCLCPP_INFO(
        get_logger(), "任务结果已落库：run_id=%lld status=%s stages=%zu",
        static_cast<long long>(r.row_id), req->status.c_str(), req->stages.size());
    } else {
      RCLCPP_ERROR(get_logger(), "任务结果落库失败：%s", r.message.c_str());
    }
  }

  // ---------------- 写线程 ----------------
  void writerLoop()
  {
    while (true) {
      std::deque<WriteCmd> batch;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait_for(
          lock, std::chrono::milliseconds(batch_ms_),
          [this]() {return stop_.load() || !queue_.empty();});
        if (!queue_.empty()) {
          batch.swap(queue_);
        } else if (stop_.load()) {
          break;
        }
      }
      if (!batch.empty()) {
        processBatch(batch);
      }
      maybeCheckpoint(false);
    }

    std::string err;
    int lf = 0;
    int cf = 0;
    if (db_.checkpoint(SQLITE_CHECKPOINT_TRUNCATE, &lf, &cf, err)) {
      RCLCPP_INFO(
        get_logger(), "退出 WAL checkpoint(TRUNCATE)：log=%d checkpointed=%d", lf, cf);
    } else {
      RCLCPP_WARN(get_logger(), "退出 WAL checkpoint(TRUNCATE) 失败：%s", err.c_str());
    }
    db_.close();
  }

  void processBatch(std::deque<WriteCmd> & batch)
  {
    std::string err;
    if (!db_.beginImmediate(err)) {
      failBatch(batch, "begin: " + err);
      return;
    }

    std::vector<CmdResult> results(batch.size());
    bool ok = true;
    int runs = 0;
    int incidents = 0;
    for (std::size_t i = 0; i < batch.size(); ++i) {
      WriteCmd & cmd = batch[i];
      if (cmd.type == CmdType::Run) {
        int64_t run_id = -1;
        if (!db_.insertRun(cmd.run, &run_id, err)) {
          ok = false;
          break;
        }
        results[i] = CmdResult{true, run_id, "ok"};
        ++runs;
        if (cmd.include_incident) {
          car_host::IncidentInput inc = cmd.incident;
          inc.run_id = run_id;
          inc.has_run_id = true;
          int64_t incident_id = -1;
          if (!db_.insertIncident(inc, &incident_id, err)) {
            ok = false;
            break;
          }
          ++incidents;
        }
      } else if (cmd.type == CmdType::Event) {
        if (!db_.insertEvent(cmd.event, err)) {
          ok = false;
          break;
        }
        results[i] = CmdResult{true, -1, "ok"};
      } else {
        int64_t incident_id = -1;
        if (!db_.insertIncident(cmd.incident, &incident_id, err)) {
          ok = false;
          break;
        }
        results[i] = CmdResult{true, incident_id, "ok"};
        ++incidents;
      }
    }

    if (ok && !db_.commit(err)) {
      ok = false;
    }
    if (!ok) {
      db_.rollback();
      failBatch(batch, err);
      return;
    }

    for (std::size_t i = 0; i < batch.size(); ++i) {
      if (batch[i].done) {
        batch[i].done->set_value(results[i]);
      }
    }
    if (runs > 0 || incidents > 0) {
      RCLCPP_INFO(
        get_logger(), "批量事务提交：%zu 条（runs=%d incidents=%d）",
        batch.size(), runs, incidents);
    }
  }

  void failBatch(std::deque<WriteCmd> & batch, const std::string & err)
  {
    RCLCPP_ERROR(get_logger(), "批量写入失败，已回滚：%s", err.c_str());
    for (auto & cmd : batch) {
      if (cmd.done) {
        cmd.done->set_value(CmdResult{false, -1, err});
      }
    }
  }

  void maybeCheckpoint(bool force)
  {
    if (!db_ready_) {
      return;
    }
    std::string err;
    int lf = 0;
    int cf = 0;
    if (force) {
      if (db_.checkpoint(SQLITE_CHECKPOINT_TRUNCATE, &lf, &cf, err)) {
        RCLCPP_INFO(
          get_logger(), "WAL checkpoint(TRUNCATE)：log=%d checkpointed=%d", lf, cf);
      } else {
        RCLCPP_WARN(get_logger(), "WAL checkpoint(TRUNCATE) 失败：%s", err.c_str());
      }
      return;
    }
    const std::uint64_t wal = db_.walSizeBytes();
    if (static_cast<int64_t>(wal) < wal_checkpoint_bytes_) {
      return;
    }
    const double now = steadyNow();
    if (now - last_checkpoint_s_ < 1.0) {
      return;
    }
    last_checkpoint_s_ = now;
    if (db_.checkpoint(SQLITE_CHECKPOINT_PASSIVE, &lf, &cf, err)) {
      RCLCPP_INFO(
        get_logger(), "WAL checkpoint(PASSIVE)：wal=%lluB log=%d checkpointed=%d",
        static_cast<unsigned long long>(wal), lf, cf);
    } else {
      RCLCPP_WARN(
        get_logger(), "WAL checkpoint(PASSIVE) 失败：%s（下次再试）", err.c_str());
    }
  }

  // ---------------- 参数与成员 ----------------
  std::string db_path_;
  double sample_hz_ = 10.0;
  double ring_seconds_ = 30.0;
  int batch_ms_ = 100;
  int64_t wal_checkpoint_bytes_ = 8LL * 1024LL * 1024LL;
  int cache_size_kb_ = 8000;
  int busy_timeout_ms_ = 5000;
  int odom_stale_ms_ = 300;
  int stale_confirm_count_ = 2;
  double stale_rearm_s_ = 1.0;
  int record_wait_ms_ = 250;
  int queue_max_ = 1024;

  std::unique_ptr<car_host::SnapshotRing> ring_;
  car_host::RecorderDb db_;
  bool db_ready_ = false;
  std::atomic<bool> stop_{false};
  std::thread writer_;

  std::mutex state_mutex_;
  TelemetryState state_;
  bool fault_event_latched_ = false;
  // 以下仅 sub_group 串行访问（timer/onStatus 都在 sub_group）
  int stale_streak_ = 0;
  bool stale_latched_ = false;
  bool was_fresh_ = false;
  double fresh_since_s_ = 0.0;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<WriteCmd> queue_;

  double last_checkpoint_s_ = 0.0;

  rclcpp::CallbackGroup::SharedPtr sub_group_;
  rclcpp::CallbackGroup::SharedPtr srv_group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr volt_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<RecordRun>::SharedPtr record_srv_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CarRecorderNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  node->shutdown();
  rclcpp::shutdown();
  return 0;
}