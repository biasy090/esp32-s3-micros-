#include <sqlite3.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "action_msgs/msg/goal_status.hpp"

#include "car_host/action/run_mission.hpp"
#include "car_host/carctl_web.hpp"
#include "car_host/stats.hpp"

namespace
{

constexpr double kPi = 3.14159265358979323846;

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

std::string defaultDbPath()
{
  const char * env = std::getenv("CAR_RECORDER_DB");
  if (env != nullptr && env[0] != '\0') {
    return std::string(env);
  }
  return expandHome("~/esp32_ros/data/car.db");
}

void printUsage(const char * argv0)
{
  std::printf(
    "用法:\n"
    "  %s bench   [--runs N] [--dist M] [--scale S] [--pause S] [--no-confirm]\n"
    "  %s report  [--last N] [--db PATH] [--csv FILE]\n"
    "  %s incidents [--last N] [--db PATH]\n"
    "  %s web status|run|cancel|stop|report [选项，详见 %s web --help]\n",
    argv0, argv0, argv0, argv0, argv0);
}

bool execSql(sqlite3 * db, const char * sql)
{
  char * msg = nullptr;
  const int rc = sqlite3_exec(db, sql, nullptr, nullptr, &msg);
  if (msg) {
    sqlite3_free(msg);
  }
  return rc == SQLITE_OK;
}

sqlite3 * openReadonly(const std::string & path, std::string & err)
{
  if (!std::ifstream(path).good()) {
    err = "数据库文件不存在或不可读: " + path;
    return nullptr;
  }
  sqlite3 * db = nullptr;
  if (sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr) !=
    SQLITE_OK)
  {
    err = std::string("打开数据库失败: ") + (db ? sqlite3_errmsg(db) : "unknown");
    if (db) {sqlite3_close(db);}
    return nullptr;
  }
  execSql(db, "PRAGMA busy_timeout=5000;");
  execSql(db, "PRAGMA query_only=ON;");
  execSql(db, "PRAGMA temp_store=MEMORY;");
  execSql(db, "PRAGMA cache_size=-8000;");
  return db;
}

std::string displayValue(double v, const std::string & unit)
{
  char buf[64];
  if (unit == "rad") {
    std::snprintf(buf, sizeof(buf), "%.1f°", v * 180.0 / kPi);
  } else {
    std::snprintf(buf, sizeof(buf), "%.3f m", v);
  }
  return std::string(buf);
}

std::string fmtTime(int64_t ts_ms)
{
  const std::time_t sec = static_cast<std::time_t>(ts_ms / 1000);
  std::tm tm {};
  localtime_r(&sec, &tm);
  char buf[64];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  return std::string(buf);
}

std::string csvQuote(const std::string & s)
{
  std::string out = "\"";
  for (char c : s) {
    if (c == '"') {
      out += "\"\"";
    } else {
      out += c;
    }
  }
  out += "\"";
  return out;
}

// ---------------- bench ----------------
std::string trimLower(std::string s)
{
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = s.find_last_not_of(" \t\r\n");
  s = s.substr(first, last - first + 1);
  for (char & c : s) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return s;
}

// 每轮结束后停车等待人工复位确认；stdin 结束或非 y 输入一律安全停止。
bool waitResetConfirm(int i, int runs)
{
  std::printf(
    "[bench %d/%d] 车辆已停稳。请将小车复位到起点并摆正车头；"
    "确认后输入 y 继续下一轮（q 结束）: ", i, runs);
  std::fflush(stdout);
  std::string line;
  if (!std::getline(std::cin, line)) {
    std::printf("\n[bench] 未收到确认（stdin 已结束），停止测试。\n");
    return false;
  }
  const std::string ans = trimLower(line);
  if (ans == "y" || ans == "yes" || ans == "1" || ans == "继续" || ans == "确认") {
    return true;
  }
  std::printf("[bench] 未确认继续（输入=%s），停止测试。\n", ans.c_str());
  return false;
}

int runBench(int runs, double dist_m, double scale, double pause_s, bool confirm)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("carctl_bench");
  using RunMission = car_host::action::RunMission;
  using Client = rclcpp_action::Client<RunMission>;
  auto client = rclcpp_action::create_client<RunMission>(node, "run_mission");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  auto spinUntil = [&](auto & fut, double timeout_s) -> bool {
      const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_s));
      while (std::chrono::steady_clock::now() < deadline) {
        if (fut.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
          return true;
        }
        if (!rclcpp::ok()) {
          return false;
        }
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return fut.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
    };

  if (!client->wait_for_action_server(std::chrono::seconds(5))) {
    std::fprintf(stderr, "等待 /run_mission Action 服务超时（5s）\n");
    rclcpp::shutdown();
    return 1;
  }

  int ok_runs = 0;
  int executed_runs = 0;
  for (int i = 1; i <= runs; ++i) {
    ++executed_runs;
    RunMission::Goal goal;
    goal.repeats = 1;
    goal.dist_m = dist_m;
    goal.scale = scale;

    Client::SendGoalOptions options;
    auto last_stage = std::make_shared<int>(-1);
    options.feedback_callback =
      [last_stage, i, runs](
      typename Client::GoalHandle::SharedPtr,
      const std::shared_ptr<const RunMission::Feedback> fb)
      {
        if (fb->stage_no != *last_stage) {
          *last_stage = fb->stage_no;
          std::printf("[bench %d/%d] 进入 %s\n", i, runs, fb->stage_name.c_str());
          std::fflush(stdout);
        }
      };

    auto goal_future = client->async_send_goal(goal, options);
    if (!spinUntil(goal_future, 5.0)) {
      std::fprintf(stderr, "[bench %d/%d] 发送目标超时，停止测试\n", i, runs);
      break;
    }
    auto gh = goal_future.get();
    if (!gh) {
      std::fprintf(stderr, "[bench %d/%d] 目标被拒绝，停止测试\n", i, runs);
      break;
    }
    auto result_future = client->async_get_result(gh);
    if (!spinUntil(result_future, 150.0)) {
      std::fprintf(stderr, "[bench %d/%d] 等待结果超时，尝试取消并停止测试\n", i, runs);
      (void)client->async_cancel_goal(gh);
      break;
    }
    const auto wrapped = result_future.get();
    const bool success =
      wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
      wrapped.result && wrapped.result->success;
    if (success) {
      ++ok_runs;
    }
    std::printf("[bench %d/%d] 状态码=%d success=%d\n%s\n",
      i, runs, static_cast<int>(wrapped.code), success ? 1 : 0,
      wrapped.result ? wrapped.result->summary.c_str() : "(no result)");
    std::fflush(stdout);

    std::printf("[bench %d/%d] 本轮结束，车辆已停稳。\n", i, runs);
    std::fflush(stdout);

    if (i < runs) {
      if (confirm) {
        if (!waitResetConfirm(i, runs)) {
          break;
        }
      } else if (pause_s > 0.0) {
        const auto end = std::chrono::steady_clock::now() +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(pause_s));
        while (std::chrono::steady_clock::now() < end && rclcpp::ok()) {
          executor.spin_some();
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
    }
  }

  rclcpp::shutdown();
  std::printf("bench 完成：已执行 %d 轮，成功 %d/%d 轮\n", executed_runs, ok_runs, runs);
  return ok_runs == runs ? 0 : 1;
}

// ---------------- report ----------------
struct RunBrief
{
  int64_t id = 0;
  std::string status;
  int64_t started_at_ms = 0;
  int64_t finished_at_ms = 0;
};

struct StagedStat
{
  std::string name;
  std::string unit;
  double target = 0.0;
  std::vector<car_host::StageStatSample> samples;
};

int runReport(int last_n, const std::string & db_path, const std::string & csv_path)
{
  std::string err;
  sqlite3 * db = openReadonly(db_path, err);
  if (!db) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }

  std::vector<RunBrief> runs;
  sqlite3_stmt * st = nullptr;
  const char * kRunsSql =
    "SELECT id, status, started_at_ms, finished_at_ms FROM runs "
    "ORDER BY started_at_ms DESC, id DESC LIMIT ?;";
  if (sqlite3_prepare_v2(db, kRunsSql, -1, &st, nullptr) != SQLITE_OK) {
    std::fprintf(stderr, "查询 runs 失败：%s\n", sqlite3_errmsg(db));
    sqlite3_close(db);
    return 1;
  }
  sqlite3_bind_int(st, 1, last_n);
  while (sqlite3_step(st) == SQLITE_ROW) {
    RunBrief r;
    r.id = sqlite3_column_int64(st, 0);
    const unsigned char * status = sqlite3_column_text(st, 1);
    r.status = status ? reinterpret_cast<const char *>(status) : "";
    r.started_at_ms = sqlite3_column_int64(st, 2);
    r.finished_at_ms = sqlite3_column_int64(st, 3);
    runs.push_back(r);
  }
  sqlite3_finalize(st);

  int succeeded = 0;
  std::map<int, StagedStat> stage_stats;
  const char * kStagesSql =
    "SELECT stage_no, name, target_value, actual_value, unit, elapsed_s "
    "FROM stages WHERE run_id=? ORDER BY run_idx, stage_no;";

  for (const auto & r : runs) {
    if (r.status != "succeeded") {
      continue;
    }
    ++succeeded;
    sqlite3_stmt * ss = nullptr;
    if (sqlite3_prepare_v2(db, kStagesSql, -1, &ss, nullptr) != SQLITE_OK) {
      std::fprintf(stderr, "查询 stages 失败：%s\n", sqlite3_errmsg(db));
      sqlite3_close(db);
      return 1;
    }
    sqlite3_bind_int64(ss, 1, r.id);
    while (sqlite3_step(ss) == SQLITE_ROW) {
      const int stage_no = sqlite3_column_int(ss, 0);
      const unsigned char * name = sqlite3_column_text(ss, 1);
      const double target = sqlite3_column_double(ss, 2);
      const double actual = sqlite3_column_double(ss, 3);
      const unsigned char * unit = sqlite3_column_text(ss, 4);
      const double elapsed = sqlite3_column_double(ss, 5);
      auto & agg = stage_stats[stage_no];
      if (agg.name.empty()) {
        agg.name = name ? reinterpret_cast<const char *>(name) : "";
        agg.target = target;
        agg.unit = unit ? reinterpret_cast<const char *>(unit) : "m";
      }
      agg.samples.push_back(car_host::StageStatSample{actual, elapsed});
    }
    sqlite3_finalize(ss);
  }

  std::printf(
    "最近 %d 轮：共 %zu 轮，成功 %d 轮（统计仅计成功轮）\n",
    last_n, runs.size(), succeeded);
  std::printf(
    "%-14s %6s %10s %12s %10s %14s %10s\n",
    "阶段", "样本", "目标", "实测均值", "σ", "最大绝对误差", "平均用时");
  for (const auto & kv : stage_stats) {
    const StagedStat & agg = kv.second;
    const car_host::StageStats st =
      car_host::computeStageStats(agg.samples, agg.target);
    const std::string target_s = displayValue(st.target, agg.unit);
    const std::string mean_s = displayValue(st.mean_actual, agg.unit);
    const std::string sigma_s = displayValue(st.stddev, agg.unit);
    const std::string maxerr_s = displayValue(st.max_abs_error, agg.unit);
    char elapsed_buf[32];
    std::snprintf(elapsed_buf, sizeof(elapsed_buf), "%.2fs", st.mean_elapsed);
    std::printf(
      "%-14s %6d %10s %12s %10s %14s %10s\n",
      agg.name.c_str(), st.count, target_s.c_str(), mean_s.c_str(),
      sigma_s.c_str(), maxerr_s.c_str(), elapsed_buf);
  }
  if (stage_stats.empty()) {
    std::printf("（没有成功轮次，暂无统计）\n");
  }

  if (!csv_path.empty()) {
    std::ofstream out(csv_path, std::ios::out | std::ios::trunc);
    if (!out) {
      std::fprintf(stderr, "无法写入 CSV：%s\n", csv_path.c_str());
      sqlite3_close(db);
      return 1;
    }
    out << "run_id,started_at,status,run_idx,stage_no,name,target_value,"
      "actual_value,unit,error_abs,elapsed_s,end_x,end_y,end_yaw_deg\n";
    out << std::fixed;
    const char * kCsvSql =
      "SELECT s.run_idx, s.stage_no, s.name, s.target_value, s.actual_value, "
      "s.unit, s.elapsed_s, s.end_x, s.end_y, s.end_yaw_deg "
      "FROM stages s WHERE s.run_id=? ORDER BY s.run_idx, s.stage_no;";
    for (const auto & r : runs) {
      sqlite3_stmt * cs = nullptr;
      if (sqlite3_prepare_v2(db, kCsvSql, -1, &cs, nullptr) != SQLITE_OK) {
        std::fprintf(stderr, "CSV 查询失败：%s\n", sqlite3_errmsg(db));
        sqlite3_close(db);
        return 1;
      }
      sqlite3_bind_int64(cs, 1, r.id);
      while (sqlite3_step(cs) == SQLITE_ROW) {
        const int run_idx = sqlite3_column_int(cs, 0);
        const int stage_no = sqlite3_column_int(cs, 1);
        const unsigned char * name = sqlite3_column_text(cs, 2);
        const double target = sqlite3_column_double(cs, 3);
        const double actual = sqlite3_column_double(cs, 4);
        const unsigned char * unit = sqlite3_column_text(cs, 5);
        const double elapsed = sqlite3_column_double(cs, 6);
        const double ex = sqlite3_column_double(cs, 7);
        const double ey = sqlite3_column_double(cs, 8);
        const double eyaw = sqlite3_column_double(cs, 9);
        out << r.id << "," << csvQuote(fmtTime(r.started_at_ms)) << ","
            << csvQuote(r.status) << "," << run_idx << "," << stage_no << ","
            << csvQuote(name ? reinterpret_cast<const char *>(name) : "") << ","
            << std::setprecision(6) << target << "," << actual << ","
            << csvQuote(unit ? reinterpret_cast<const char *>(unit) : "") << ","
            << std::fabs(actual - target) << "," << elapsed << ","
            << ex << "," << ey << "," << eyaw << "\n";
      }
      sqlite3_finalize(cs);
    }
    out.close();
    std::printf("CSV 已导出：%s\n", csv_path.c_str());
  }

  sqlite3_close(db);
  return 0;
}

// ---------------- incidents ----------------
int runIncidents(int last_n, const std::string & db_path)
{
  std::string err;
  sqlite3 * db = openReadonly(db_path, err);
  if (!db) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }
  sqlite3_stmt * st = nullptr;
  const char * sql =
    "SELECT id, ts_ms, COALESCE(run_id, -1), kind, detail, sample_count "
    "FROM incidents ORDER BY ts_ms DESC, id DESC LIMIT ?;";
  if (sqlite3_prepare_v2(db, sql, -1, &st, nullptr) != SQLITE_OK) {
    std::fprintf(stderr, "查询 incidents 失败：%s\n", sqlite3_errmsg(db));
    sqlite3_close(db);
    return 1;
  }
  sqlite3_bind_int(st, 1, last_n);
  std::printf("%-6s %-20s %-18s %-16s %8s  %s\n",
    "id", "时间", "kind", "run_id", "samples", "detail");
  int rows = 0;
  while (sqlite3_step(st) == SQLITE_ROW) {
    const int64_t id = sqlite3_column_int64(st, 0);
    const int64_t ts = sqlite3_column_int64(st, 1);
    const int64_t run_id = sqlite3_column_int64(st, 2);
    const unsigned char * kind = sqlite3_column_text(st, 3);
    const unsigned char * detail = sqlite3_column_text(st, 4);
    const int samples = sqlite3_column_int(st, 5);
    std::printf("%-6lld %-20s %-18s %-16lld %8d  %s\n",
      static_cast<long long>(id), fmtTime(ts).c_str(),
      kind ? reinterpret_cast<const char *>(kind) : "",
      static_cast<long long>(run_id), samples,
      detail ? reinterpret_cast<const char *>(detail) : "");
    ++rows;
  }
  sqlite3_finalize(st);
  if (rows == 0) {
    std::printf("暂无故障黑匣子记录\n");
  }
  sqlite3_close(db);
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    printUsage(argv[0]);
    return 2;
  }
  const std::string cmd = argv[1];
  if (cmd == "-h" || cmd == "--help") {
    printUsage(argv[0]);
    return 0;
  }
  if (cmd == "web") {
    return car_host::carctl_web::runWebCli(argc, argv);
  }

  int runs = 3;
  int last_n = 20;
  double dist_m = 0.5;
  double scale = 1.0;
  double pause_s = 1.0;
  bool confirm = true;
  std::string db_path = defaultDbPath();
  std::string csv_path;

  for (int i = 2; i < argc; ++i) {
    const std::string arg = argv[i];
    auto needValue = [&](const char * name) -> const char * {
        if (i + 1 >= argc) {
          std::fprintf(stderr, "%s 缺少参数值\n", name);
          std::exit(2);
        }
        return argv[++i];
      };
    if (arg == "--runs") {
      runs = std::atoi(needValue("--runs"));
    } else if (arg == "--dist") {
      dist_m = std::atof(needValue("--dist"));
    } else if (arg == "--scale") {
      scale = std::atof(needValue("--scale"));
    } else if (arg == "--pause") {
      pause_s = std::atof(needValue("--pause"));
    } else if (arg == "--no-confirm") {
      confirm = false;
    } else if (arg == "--last") {
      last_n = std::atoi(needValue("--last"));
    } else if (arg == "--db") {
      db_path = expandHome(needValue("--db"));
    } else if (arg == "--csv") {
      csv_path = needValue("--csv");
    } else {
      std::fprintf(stderr, "未知参数：%s\n", arg.c_str());
      printUsage(argv[0]);
      return 2;
    }
  }
  if (runs < 1) {runs = 1;}
  if (runs > 20) {runs = 20;}
  if (last_n < 1) {last_n = 1;}
  if (dist_m <= 0.0) {dist_m = 0.5;}
  if (scale <= 0.0) {scale = 1.0;}
  if (pause_s < 0.0) {pause_s = 0.0;}

  if (cmd == "bench") {
    return runBench(runs, dist_m, scale, pause_s, confirm);
  }
  if (cmd == "report") {
    return runReport(last_n, db_path, csv_path);
  }
  if (cmd == "incidents") {
    return runIncidents(last_n, db_path);
  }
  std::fprintf(stderr, "未知子命令：%s\n", cmd.c_str());
  printUsage(argv[0]);
  return 2;
}