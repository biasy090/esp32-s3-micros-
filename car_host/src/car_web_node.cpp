#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"

#include "httplib.h"
#include <nlohmann/json.hpp>

#include "car_host/live_frame.hpp"
#include "car_host/mission_bridge.hpp"
#include "car_host/telemetry_cache.hpp"
#include "car_host/web_db.hpp"
#include "car_host/web_state.hpp"

namespace
{

using json = nlohmann::json;

double yawFromQuaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

int64_t steadyNowMs()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    clock::now().time_since_epoch()).count();
}

int64_t wallNowMs()
{
  using clock = std::chrono::system_clock;
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    clock::now().time_since_epoch()).count();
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

std::string dumpJson(const json & j)
{
  return j.dump(-1, ' ', false, json::error_handler_t::replace);
}

void setJson(httplib::Response & res, int status, const json & j)
{
  res.status = status;
  res.set_header("Cache-Control", "no-store");
  res.set_content(dumpJson(j), "application/json; charset=utf-8");
}

void setError(
  httplib::Response & res, int status, const std::string & code,
  const std::string & message, const std::string & field = "")
{
  json j;
  j["error"] = code;
  j["message"] = message;
  if (!field.empty()) {
    j["field"] = field;
  }
  setJson(res, status, j);
}

json missionToJson(const car_host::MissionStatus & m)
{
  json j;
  j["state"] = car_host::toString(m.state);
  j["accepted"] = m.accepted;
  j["cancel_requested"] = m.cancel_requested;
  j["cancel_accepted"] = m.cancel_accepted;
  j["terminal_confirmed"] = m.terminal_confirmed;
  j["success"] = m.success;
  j["summary"] = m.summary;
  j["error"] = m.error;
  j["goal"] = {
    {"repeats", m.goal_repeats},
    {"dist_m", m.goal_dist_m},
    {"scale", m.goal_scale}
  };
  j["progress"] = {
    {"run_idx", m.run_idx},
    {"repeats", m.repeats},
    {"stage_no", m.stage_no},
    {"stage_name", m.stage_name},
    {"progress", m.progress},
    {"fwd", m.fwd},
    {"lat", m.lat},
    {"dyaw_deg", m.dyaw_deg},
    {"elapsed_s", m.elapsed_s}
  };
  j["started_at_ms"] = m.started_at_ms;
  j["finished_at_ms"] = m.finished_at_ms;
  return j;
}

json telemetryToJson(const car_host::TelemetrySnapshot & s)
{
  json j;
  j["odom"] = {
    {"seen", s.odom_seen},
    {"x", s.x},
    {"y", s.y},
    {"yaw", s.yaw},
    {"vx", s.vx},
    {"vy", s.vy},
    {"wz", s.wz},
    {"age_ms", s.odom_age_ms},
    {"hz", s.odom_hz},
    {"count", s.odom_count},
    {"fresh", s.odom_fresh}
  };
  j["status"] = {
    {"seen", s.status_seen},
    {"value", s.status_value},
    {"fault", s.fault},
    {"low_battery", s.low_battery},
    {"age_ms", s.status_age_ms},
    {"hz", s.status_hz},
    {"count", s.status_count},
    {"fresh", s.status_fresh}
  };
  j["battery"] = {
    {"seen", s.battery_seen},
    {"voltage", s.battery_v},
    {"age_ms", s.battery_age_ms},
    {"hz", s.battery_hz},
    {"count", s.battery_count},
    {"fresh", s.battery_fresh}
  };
  return j;
}

json runToJson(const car_host::web::RunSummary & r)
{
  return {
    {"id", r.id},
    {"started_at_ms", r.started_at_ms},
    {"finished_at_ms", r.finished_at_ms},
    {"repeats", r.repeats},
    {"dist_m", r.dist_m},
    {"scale", r.scale},
    {"status", r.status},
    {"summary", r.summary}
  };
}

json stageToJson(const car_host::web::StageDetail & s)
{
  return {
    {"run_idx", s.run_idx},
    {"stage_no", s.stage_no},
    {"name", s.name},
    {"target_desc", s.target_desc},
    {"actual_desc", s.actual_desc},
    {"target_value", s.target_value},
    {"actual_value", s.actual_value},
    {"unit", s.unit},
    {"elapsed_s", s.elapsed_s},
    {"end_x", s.end_x},
    {"end_y", s.end_y},
    {"end_yaw_deg", s.end_yaw_deg},
    {"ok", s.ok},
    {"aborted", s.aborted}
  };
}

void setDbError(httplib::Response & res, const car_host::web::DbResult & r)
{
  if (r.not_found) {
    setError(res, 404, "not_found", r.message);
  } else if (r.unavailable) {
    setError(res, 503, "db_unavailable", r.message);
  } else {
    setError(res, 500, "db_error", r.message);
  }
}

bool parseLastParam(
  const httplib::Request & req, int & last, int & default_value,
  httplib::Response & res)
{
  default_value = 20;
  if (!req.has_param("last")) {
    last = default_value;
    return true;
  }
  if (!car_host::web::parseBoundedInt(req.get_param_value("last"), 20, 1, 100, last)) {
    setError(res, 400, "invalid_request", "last 必须是 1..100 的整数", "last");
    return false;
  }
  return true;
}

template<typename Fn>
httplib::Server::Handler guarded(Fn fn)
{
  return [fn = std::move(fn)](const httplib::Request & req, httplib::Response & res) {
           try {
             fn(req, res);
           } catch (const std::exception & e) {
             setError(res, 500, "internal_error", e.what());
           } catch (...) {
             setError(res, 500, "internal_error", "unknown error");
           }
         };
}

class WsCountGuard
{
public:
  explicit WsCountGuard(std::atomic<int> & count)
  : count_(count) {}
  ~WsCountGuard() {count_.fetch_sub(1);}

  WsCountGuard(const WsCountGuard &) = delete;
  WsCountGuard & operator=(const WsCountGuard &) = delete;

private:
  std::atomic<int> & count_;
};

}  // namespace

class CarWebNode : public rclcpp::Node
{
public:
  CarWebNode()
  : rclcpp::Node("car_web")
  {
    bind_host_ = declare_parameter<std::string>("bind_host", "127.0.0.1");
    port_ = declare_parameter<int>("port", 8080);
    max_ws_clients_ = declare_parameter<int>("max_ws_clients", 4);
    thread_pool_size_ = declare_parameter<int>("thread_pool_size", 24);
    ws_period_ms_ = declare_parameter<int>("ws_period_ms", 100);
    ws_read_timeout_ms_ = declare_parameter<int>("ws_read_timeout_ms", 50);
    ws_ping_interval_s_ = declare_parameter<int>("ws_ping_interval_s", 10);
    ws_max_missed_pongs_ = declare_parameter<int>("ws_max_missed_pongs", 2);

    const int odom_timeout_ms = declare_parameter<int>("odom_timeout_ms", 500);
    const int status_timeout_ms = declare_parameter<int>("status_timeout_ms", 3000);
    const int battery_timeout_ms = declare_parameter<int>("battery_timeout_ms", 5000);

    const std::string db_path =
      expandHome(declare_parameter<std::string>("db_path", "~/esp32_ros/data/car.db"));
    const int db_busy_timeout_ms = declare_parameter<int>("db_busy_timeout_ms", 2000);

    const std::string action_name =
      declare_parameter<std::string>("action_name", "/run_mission");
    const std::string submit_service =
      declare_parameter<std::string>("submit_service", "/car_gateway/submit_cmd");
    const std::string revoke_service =
      declare_parameter<std::string>("revoke_service", "/car_gateway/revoke");
    const double goal_timeout_s = declare_parameter<double>("goal_response_timeout_s", 4.0);
    const double cancel_timeout_s = declare_parameter<double>("cancel_timeout_s", 5.0);
    const double run_timeout_s = declare_parameter<double>("run_timeout_s", 900.0);

    std::string web_root = declare_parameter<std::string>("web_root", "");
    if (web_root.empty()) {
      try {
        web_root = ament_index_cpp::get_package_share_directory("car_host") + "/web";
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "获取包 share 目录失败：%s", e.what());
      }
    }
    index_path_ = web_root + "/index.html";

    bind_host_ = bind_host_.empty() ? "127.0.0.1" : bind_host_;
    port_ = (port_ >= 1 && port_ <= 65535) ? port_ : 8080;
    max_ws_clients_ = std::max(1, std::min(32, max_ws_clients_));
    ws_period_ms_ = std::max(50, std::min(1000, ws_period_ms_));
    ws_read_timeout_ms_ = std::max(10, std::min(1000, ws_read_timeout_ms_));
    ws_ping_interval_s_ = std::max(1, ws_ping_interval_s_);
    ws_max_missed_pongs_ = std::max(1, ws_max_missed_pongs_);
    thread_pool_size_ = std::max(thread_pool_size_, max_ws_clients_ + 6);

    cache_ = std::make_unique<car_host::TelemetryCache>(
      odom_timeout_ms, status_timeout_ms, battery_timeout_ms);
    db_ = std::make_unique<car_host::web::WebDb>(db_path, db_busy_timeout_ms);
    gateway_ = std::make_unique<car_host::GatewayBridge>(
      this, submit_service, revoke_service);
    mission_ = std::make_unique<car_host::MissionBridge>(
      this, action_name, goal_timeout_s, cancel_timeout_s, run_timeout_s);

    loadIndexHtml();
    setupSubscriptions();

    live_timer_ = create_wall_timer(
      std::chrono::milliseconds(ws_period_ms_), [this]() {publishLiveFrame();});

    RCLCPP_INFO(
      get_logger(),
      "car_web started: bind=%s:%d ws_clients<=%d pool=%d db=%s index=%s",
      bind_host_.c_str(), port_, max_ws_clients_, thread_pool_size_,
      db_path.c_str(), index_path_.c_str());
  }

  ~CarWebNode() override
  {
    stopHttp();
    if (mission_) {
      mission_->stop();
    }
  }

  void startHttp()
  {
    if (server_) {
      return;
    }
    stop_http_.store(false);
    server_ = std::make_unique<httplib::Server>();
    server_->set_payload_max_length(car_host::web::kMaxBodyBytes);
    server_->set_write_timeout(2, 0);
    server_->set_websocket_ping_interval(ws_ping_interval_s_);
    server_->set_websocket_max_missed_pongs(ws_max_missed_pongs_);
    server_->new_task_queue = [this]() {
        return new httplib::ThreadPool(static_cast<size_t>(thread_pool_size_));
      };
    server_->set_exception_handler(
      [](const httplib::Request &, httplib::Response & res, std::exception_ptr ep) {
        std::string msg = "unknown error";
        try {
          if (ep) {
            std::rethrow_exception(ep);
          }
        } catch (const std::exception & e) {
          msg = e.what();
        } catch (...) {
        }
        setError(res, 500, "internal_error", msg);
      });

    registerRoutes();

    http_thread_ = std::thread([this]() {
        RCLCPP_INFO(
          get_logger(),
          "HTTP listening on http://%s:%d (WS /ws/live, max_ws=%d)",
          bind_host_.c_str(), port_, max_ws_clients_);
        if (!server_->listen(bind_host_, port_)) {
          http_failed_.store(true);
          RCLCPP_ERROR(
            get_logger(), "HTTP listen 失败：%s:%d（端口被占用或地址不可用）",
            bind_host_.c_str(), port_);
        }
      });
  }

  void stopHttp()
  {
    stop_http_.store(true);
    if (server_) {
      server_->stop();
    }
    if (http_thread_.joinable() && http_thread_.get_id() != std::this_thread::get_id()) {
      http_thread_.join();
    }
    server_.reset();
  }

  bool httpFailed() const {return http_failed_.load();}

private:
  void setupSubscriptions()
  {
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        const auto & p = msg->pose.pose.position;
        const auto & q = msg->pose.pose.orientation;
        cache_->updateOdom(
          p.x, p.y, yawFromQuaternion(q.x, q.y, q.z, q.w),
          msg->twist.twist.linear.x, msg->twist.twist.linear.y,
          msg->twist.twist.angular.z, steadyNowMs());
      });
    status_sub_ = create_subscription<std_msgs::msg::Int32>(
      "/status", qos,
      [this](const std_msgs::msg::Int32::SharedPtr msg) {
        cache_->updateStatus(msg->data, steadyNowMs());
      });
    battery_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/battery_voltage", qos,
      [this](const std_msgs::msg::Float32::SharedPtr msg) {
        cache_->updateBattery(msg->data, steadyNowMs());
      });
  }

  void loadIndexHtml()
  {
    std::ifstream in(index_path_, std::ios::binary);
    if (!in) {
      RCLCPP_ERROR(get_logger(), "静态页面不存在：%s", index_path_.c_str());
      return;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    index_html_ = ss.str();
    RCLCPP_INFO(get_logger(), "已加载静态页面 %s（%zu 字节）", index_path_.c_str(), index_html_.size());
  }

  json buildLiveJson(const std::string & type)
  {
    const auto snap = cache_->snapshot(steadyNowMs());
    const auto mission = mission_->status();
    json j;
    j["type"] = type;
    j["ts_ms"] = wallNowMs();
    j["robot_link"] = snap.robot_link;
    j["odom_age_ms"] = snap.odom_age_ms;
    j["telemetry"] = telemetryToJson(snap);
    j["mission"] = missionToJson(mission);
    j["web"] = {
      {"ws_clients", ws_clients_.load()},
      {"max_ws_clients", max_ws_clients_},
      {"bind_host", bind_host_},
      {"port", port_}
    };
    j["db"] = {
      {"path", db_->path()},
      {"available", true}
    };
    return j;
  }

  void publishLiveFrame()
  {
    try {
      const std::string payload = dumpJson(buildLiveJson("live"));
      live_slot_.publish(payload);
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "生成实时帧失败：%s", e.what());
    }
  }

  void registerRoutes()
  {
    server_->Get(
      "/", guarded([this](const httplib::Request &, httplib::Response & res) {
        if (index_html_.empty()) {
          setError(res, 500, "index_missing", "web/index.html 未加载: " + index_path_);
          return;
        }
        res.status = 200;
        res.set_header("Cache-Control", "no-store");
        res.set_content(index_html_, "text/html; charset=utf-8");
      }));

    server_->Get(
      "/api/status", guarded([this](const httplib::Request &, httplib::Response & res) {
        setJson(res, 200, buildLiveJson("status"));
      }));

    server_->Get(
      "/api/link", guarded([this](const httplib::Request &, httplib::Response & res) {
        const auto snap = cache_->snapshot(steadyNowMs());
        json j;
        j["type"] = "link";
        j["ts_ms"] = wallNowMs();
        j["robot_link"] = snap.robot_link;
        j["odom_timeout_ms"] = cache_->odomTimeoutMs();
        j["odom_age_ms"] = snap.odom_age_ms;
        j["telemetry"] = telemetryToJson(snap);
        setJson(res, 200, j);
      }));

    server_->Get(
      "/api/runs", guarded([this](const httplib::Request & req, httplib::Response & res) {
        int last = 20;
        int def = 20;
        if (!parseLastParam(req, last, def, res)) {
          return;
        }
        std::vector<car_host::web::RunSummary> runs;
        const auto r = db_->listRuns(last, runs);
        if (!r.ok) {
          setDbError(res, r);
          return;
        }
        json arr = json::array();
        for (const auto & run : runs) {
          arr.push_back(runToJson(run));
        }
        json j;
        j["last"] = last;
        j["runs"] = std::move(arr);
        setJson(res, 200, j);
      }));

    server_->Get(
      R"(/api/runs/(\d+))",
      guarded([this](const httplib::Request & req, httplib::Response & res) {
        int64_t id = 0;
        if (!car_host::web::parsePositiveId(req.matches[1].str(), id)) {
          setError(res, 400, "invalid_request", "run id 必须是正整数", "id");
          return;
        }
        car_host::web::RunSummary run;
        std::vector<car_host::web::StageDetail> stages;
        const auto r = db_->getRun(id, run, stages);
        if (!r.ok) {
          setDbError(res, r);
          return;
        }
        json arr = json::array();
        for (const auto & s : stages) {
          arr.push_back(stageToJson(s));
        }
        json j;
        j["run"] = runToJson(run);
        j["stages"] = std::move(arr);
        setJson(res, 200, j);
      }));

    server_->Get(
      "/api/stats", guarded([this](const httplib::Request & req, httplib::Response & res) {
        int last = 20;
        int def = 20;
        if (!parseLastParam(req, last, def, res)) {
          return;
        }
        car_host::web::StatsResult stats;
        const auto r = db_->stageStats(last, stats);
        if (!r.ok) {
          setDbError(res, r);
          return;
        }
        json arr = json::array();
        for (const auto & s : stats.stages) {
          arr.push_back({
            {"stage_no", s.stage_no},
            {"name", s.name},
            {"unit", s.unit},
            {"count", s.count},
            {"target", s.target},
            {"mean_actual", s.mean_actual},
            {"stddev", s.stddev},
            {"max_abs_error", s.max_abs_error},
            {"mean_elapsed", s.mean_elapsed}
          });
        }
        json j;
        j["last"] = last;
        j["total_runs"] = stats.total_runs;
        j["succeeded_runs"] = stats.succeeded_runs;
        j["stages"] = std::move(arr);
        setJson(res, 200, j);
      }));

    server_->Get(
      "/api/incidents", guarded([this](const httplib::Request & req, httplib::Response & res) {
        int last = 20;
        int def = 20;
        if (!parseLastParam(req, last, def, res)) {
          return;
        }
        std::vector<car_host::web::IncidentRow> incidents;
        const auto r = db_->listIncidents(last, incidents);
        if (!r.ok) {
          setDbError(res, r);
          return;
        }
        json arr = json::array();
        for (const auto & in : incidents) {
          arr.push_back({
            {"id", in.id},
            {"ts_ms", in.ts_ms},
            {"run_id", in.has_run_id ? json(in.run_id) : json(nullptr)},
            {"kind", in.kind},
            {"detail", in.detail},
            {"sample_count", in.sample_count}
          });
        }
        json j;
        j["last"] = last;
        j["incidents"] = std::move(arr);
        setJson(res, 200, j);
      }));

    server_->Post(
      "/api/mission", guarded([this](const httplib::Request & req, httplib::Response & res) {
        const auto parsed = car_host::web::parseMissionRequest(req.body);
        if (!parsed.ok) {
          setError(
            res, 400, "invalid_request", parsed.message, parsed.field);
          return;
        }
        car_host::MissionParams params;
        params.repeats = parsed.value.repeats;
        params.dist_m = parsed.value.dist_m;
        params.scale = parsed.value.scale;
        std::string err;
        if (!mission_->start(params, err)) {
          const auto st = mission_->status();
          const bool active = st.state == car_host::MissionState::Starting ||
            st.state == car_host::MissionState::Running ||
            st.state == car_host::MissionState::CancelRequested ||
            st.state == car_host::MissionState::CancelUnconfirmed;
          if (active) {
            setError(res, 409, "mission_conflict", err);
          } else {
            setError(res, 503, "mission_unavailable", err);
          }
          return;
        }
        json j;
        j["accepted"] = true;
        j["message"] = "任务已提交，等待 Action 服务端接受";
        j["mission"] = missionToJson(mission_->status());
        setJson(res, 202, j);
      }));

    server_->Post(
      "/api/mission/cancel",
      guarded([this](const httplib::Request &, httplib::Response & res) {
        std::string info;
        const bool canceled = mission_->cancel(info);
        if (!canceled) {
          setError(res, 409, "no_active_mission", info);
          return;
        }
        json j;
        j["cancel_requested"] = true;
        j["message"] = info;
        j["mission"] = missionToJson(mission_->status());
        setJson(res, 202, j);
      }));

    server_->Post(
      "/api/cmd", guarded([this](const httplib::Request & req, httplib::Response & res) {
        const auto parsed = car_host::web::parseCmdRequest(req.body);
        if (!parsed.ok) {
          setError(res, 400, "invalid_request", parsed.message, parsed.field);
          return;
        }
        const auto out = gateway_->submitManual(
          parsed.value.vx, parsed.value.vy, parsed.value.wz,
          static_cast<double>(parsed.value.lease_ms) / 1000.0);
        if (out.ok) {
          setJson(res, 200, {{"accepted", true}, {"reason", out.message}});
        } else if (!out.service_ready) {
          setError(res, 503, "gateway_unavailable", out.message);
        } else if (out.timeout) {
          setError(res, 504, "gateway_timeout", out.message);
        } else {
          setError(res, 409, "gateway_rejected", out.message);
        }
      }));

    server_->Post(
      "/api/stop", guarded([this](const httplib::Request &, httplib::Response & res) {
        std::string cancel_info;
        const bool cancel_requested = mission_->cancel(cancel_info);
        const auto revoke = gateway_->revoke();
        const auto snap = cache_->snapshot(steadyNowMs());
        const auto mission = mission_->status();
        json j;
        j["stop_requested"] = true;
        j["cancel_requested"] = cancel_requested;
        j["cancel_message"] = cancel_info;
        j["revoke_ok"] = revoke.ok;
        j["revoke_service_ready"] = revoke.service_ready;
        j["revoke_timeout"] = revoke.timeout;
        j["revoke_message"] = revoke.message;
        j["terminal_confirmed"] = mission.terminal_confirmed;
        j["mission_state"] = car_host::toString(mission.state);
        j["robot_link"] = snap.robot_link;
        j["note"] = "急停请求已发出；物理停止由网关租约与固件 300ms 看门狗兜底，未确认物理已停";
        setJson(res, 200, j);
      }));

    server_->WebSocket(
      "/ws/live",
      [this](const httplib::Request &, httplib::ws::WebSocket & ws) {
        int cur = ws_clients_.load();
        for (;;) {
          if (cur >= max_ws_clients_) {
            ws.send(dumpJson(
              {{"type", "error"}, {"error", "too_many_ws_clients"},
              {"message", "WebSocket 连接数已达上限"}}));
            ws.close(httplib::ws::CloseStatus::PolicyViolation, "too many clients");
            return;
          }
          if (ws_clients_.compare_exchange_weak(cur, cur + 1)) {
            break;
          }
        }
        WsCountGuard guard(ws_clients_);
        try {
          ws.set_read_timeout(std::chrono::milliseconds(ws_read_timeout_ms_));
          uint64_t last_seq = 0;
          std::string incoming;
          while (ws.is_open() && !stop_http_.load()) {
            const auto frame = live_slot_.latest();
            if (frame.json && frame.seq != last_seq) {
              if (!ws.send(*frame.json)) {
                break;
              }
              last_seq = frame.seq;
            }
            const auto rr = ws.read(incoming);
            if (rr == httplib::ws::Timeout) {
              continue;
            }
            if (rr == httplib::ws::Text || rr == httplib::ws::Binary) {
              continue;
            }
            break;
          }
        } catch (const std::exception & e) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "WebSocket 异常：%s", e.what());
        }
        ws.close();
      });
  }

  std::string bind_host_;
  int port_ = 8080;
  int max_ws_clients_ = 4;
  int thread_pool_size_ = 24;
  int ws_period_ms_ = 100;
  int ws_read_timeout_ms_ = 50;
  int ws_ping_interval_s_ = 10;
  int ws_max_missed_pongs_ = 2;

  std::unique_ptr<car_host::TelemetryCache> cache_;
  std::unique_ptr<car_host::web::WebDb> db_;
  std::unique_ptr<car_host::GatewayBridge> gateway_;
  std::unique_ptr<car_host::MissionBridge> mission_;

  std::string index_path_;
  std::string index_html_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr battery_sub_;
  rclcpp::TimerBase::SharedPtr live_timer_;

  car_host::LiveFrameSlot live_slot_;
  std::atomic<int> ws_clients_{0};
  std::atomic<bool> stop_http_{false};
  std::atomic<bool> http_failed_{false};

  std::unique_ptr<httplib::Server> server_;
  std::thread http_thread_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CarWebNode>();

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  node->startHttp();
  executor.spin();

  node->stopHttp();
  rclcpp::shutdown();
  return 0;
}