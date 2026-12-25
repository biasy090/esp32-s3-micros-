#ifndef CAR_HOST__CARCTL_WEB_HPP_
#define CAR_HOST__CARCTL_WEB_HPP_

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace car_host
{
namespace carctl_web
{

struct BaseUrl
{
  std::string host = "127.0.0.1";
  int port = 8080;
};

inline bool parseBaseUrl(const std::string & text, BaseUrl & out, std::string & err)
{
  std::string s = text;
  while (!s.empty() && s.back() == '/') {
    s.pop_back();
  }
  const std::string prefix = "http://";
  if (s.rfind(prefix, 0) != 0) {
    err = "URL 必须以 http:// 开头（car_web 默认不启用 TLS）";
    return false;
  }
  const std::string rest = s.substr(prefix.size());
  if (rest.empty()) {
    err = "URL 缺少主机名";
    return false;
  }
  if (rest.find('/') != std::string::npos) {
    err = "URL 不支持路径前缀，格式应为 http://host:port";
    return false;
  }
  std::string host;
  int port = 80;
  const auto colon = rest.rfind(':');
  if (colon != std::string::npos) {
    host = rest.substr(0, colon);
    const std::string port_text = rest.substr(colon + 1);
    if (port_text.empty() || port_text.size() > 5) {
      err = "端口无效";
      return false;
    }
    for (char c : port_text) {
      if (!std::isdigit(static_cast<unsigned char>(c))) {
        err = "端口必须是 1..65535 的整数";
        return false;
      }
    }
    port = std::atoi(port_text.c_str());
    if (port < 1 || port > 65535) {
      err = "端口范围是 1..65535";
      return false;
    }
  } else {
    host = rest;
  }
  if (host.empty()) {
    err = "主机名不能为空";
    return false;
  }
  out.host = host;
  out.port = port;
  err.clear();
  return true;
}

namespace detail
{

inline const nlohmann::json & objField(const nlohmann::json & j, const char * key)
{
  static const nlohmann::json kEmpty = nlohmann::json::object();
  if (!j.is_object()) {
    return kEmpty;
  }
  const auto it = j.find(key);
  return (it != j.end() && it->is_object()) ? *it : kEmpty;
}

inline const nlohmann::json & arrField(const nlohmann::json & j, const char * key)
{
  static const nlohmann::json kEmpty = nlohmann::json::array();
  if (!j.is_object()) {
    return kEmpty;
  }
  const auto it = j.find(key);
  return (it != j.end() && it->is_array()) ? *it : kEmpty;
}

inline bool getBool(const nlohmann::json & j, const char * key, bool & out)
{
  if (!j.is_object()) {
    return false;
  }
  const auto it = j.find(key);
  if (it == j.end() || !it->is_boolean()) {
    return false;
  }
  out = it->get<bool>();
  return true;
}

inline bool getNum(const nlohmann::json & j, const char * key, double & out)
{
  if (!j.is_object()) {
    return false;
  }
  const auto it = j.find(key);
  if (it == j.end() || !it->is_number()) {
    return false;
  }
  const double v = it->get<double>();
  if (!std::isfinite(v)) {
    return false;
  }
  out = v;
  return true;
}

inline bool getInt(const nlohmann::json & j, const char * key, int & out)
{
  double v = 0.0;
  if (!getNum(j, key, v)) {
    return false;
  }
  out = static_cast<int>(std::llround(v));
  return true;
}

inline bool getStr(const nlohmann::json & j, const char * key, std::string & out)
{
  if (!j.is_object()) {
    return false;
  }
  const auto it = j.find(key);
  if (it == j.end() || !it->is_string()) {
    return false;
  }
  out = it->get<std::string>();
  return true;
}

inline std::string fmtFixed(double v, int prec)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
  return std::string(buf);
}

inline std::string fmtGeneral(double v, int prec)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*g", prec, v);
  return std::string(buf);
}

inline std::string yesNo(bool v)
{
  return v ? "是" : "否";
}

constexpr double kPi = 3.14159265358979323846;

inline std::string displayValue(double v, const std::string & unit)
{
  char buf[64];
  if (unit == "rad") {
    std::snprintf(buf, sizeof(buf), "%.1f°", v * 180.0 / kPi);
  } else {
    std::snprintf(buf, sizeof(buf), "%.3f m", v);
  }
  return std::string(buf);
}

inline std::string displayProgress(double v, int stage_no)
{
  char buf[64];
  if (stage_no >= 5) {
    std::snprintf(buf, sizeof(buf), "%.1f°", v * 180.0 / kPi);
  } else {
    std::snprintf(buf, sizeof(buf), "%.3f m", v);
  }
  return std::string(buf);
}

inline std::string csvQuote(const std::string & s)
{
  std::string out = "\"";
  for (char c : s) {
    if (c == '"') {
      out += "\"\"";
    } else {
      out.push_back(c);
    }
  }
  out.push_back('"');
  return out;
}

inline std::string stageLabel(int stage_no, const std::string & name)
{
  std::string out = name;
  const std::string prefix = "S" + std::to_string(stage_no) + " ";
  if (out.rfind(prefix, 0) == 0) {
    out = out.substr(prefix.size());
  }
  return "S" + std::to_string(stage_no) + " " + out;
}

}  // namespace detail

inline std::string formatMissionProgress(
  const nlohmann::json & mission, int fallback_repeats, double fallback_dist_m);

inline std::string formatStatusJson(const nlohmann::json & j)
{
  using namespace detail;
  const auto & tel = objField(j, "telemetry");
  const auto & odom = objField(tel, "odom");
  const auto & st = objField(tel, "status");
  const auto & bat = objField(tel, "battery");
  const auto & mission = objField(j, "mission");
  const auto & web = objField(j, "web");
  const auto & db = objField(j, "db");

  bool robot_link = false;
  getBool(j, "robot_link", robot_link);

  bool odom_seen = false;
  getBool(odom, "seen", odom_seen);
  double hz = 0.0, age = 0.0;
  getNum(odom, "hz", hz);
  getNum(odom, "age_ms", age);
  double x = 0.0, y = 0.0, yaw = 0.0, vx = 0.0, vy = 0.0, wz = 0.0;
  getNum(odom, "x", x);
  getNum(odom, "y", y);
  getNum(odom, "yaw", yaw);
  getNum(odom, "vx", vx);
  getNum(odom, "vy", vy);
  getNum(odom, "wz", wz);

  bool status_seen = false, fault = false, low_bat = false;
  int status_value = 0;
  getBool(st, "seen", status_seen);
  getBool(st, "fault", fault);
  getBool(st, "low_battery", low_bat);
  getInt(st, "value", status_value);

  bool bat_seen = false;
  double voltage = 0.0;
  double bat_age = 0.0;
  getBool(bat, "seen", bat_seen);
  getNum(bat, "voltage", voltage);
  getNum(bat, "age_ms", bat_age);

  std::string state = "unknown";
  getStr(mission, "state", state);
  bool accepted = false, cancel_requested = false, terminal = false, success = false;
  getBool(mission, "accepted", accepted);
  getBool(mission, "cancel_requested", cancel_requested);
  getBool(mission, "terminal_confirmed", terminal);
  getBool(mission, "success", success);

  int goal_repeats = 1;
  getInt(objField(mission, "goal"), "repeats", goal_repeats);
  double goal_dist = 0.5;
  getNum(objField(mission, "goal"), "dist_m", goal_dist);

  int ws_clients = 0, max_ws = 0, port = 0;
  getInt(web, "ws_clients", ws_clients);
  getInt(web, "max_ws_clients", max_ws);
  getInt(web, "port", port);
  std::string bind_host;
  getStr(web, "bind_host", bind_host);

  std::string db_path;
  bool db_available = false;
  getStr(db, "path", db_path);
  getBool(db, "available", db_available);

  std::ostringstream os;
  os << "链路: car_web↔机器人 " << (robot_link ? "在线" : "离线");
  if (odom_seen) {
    os << " (odom " << fmtFixed(hz, 1) << " Hz, age " << fmtFixed(age, 0) << " ms)";
  } else {
    os << " (odom 无数据)";
  }
  os << "\n";
  os << "位姿: x=" << fmtFixed(x, 3) << " y=" << fmtFixed(y, 3)
     << " m, yaw=" << fmtFixed(yaw * 180.0 / kPi, 2)
     << "°, vx=" << fmtFixed(vx, 2) << " vy=" << fmtFixed(vy, 2)
     << " wz=" << fmtFixed(wz, 2) << "\n";
  os << "状态: ";
  if (status_seen) {
    os << "status=" << status_value << " fault=" << yesNo(fault)
       << " 低电=" << yesNo(low_bat);
  } else {
    os << "status 无数据";
  }
  os << "; 电池=";
  if (bat_seen) {
    os << fmtFixed(voltage, 2) << " V (age " << fmtFixed(bat_age, 0) << " ms)";
  } else {
    os << "--";
  }
  os << "\n";
  os << "任务: state=" << state
     << " accepted=" << yesNo(accepted)
     << " cancel_requested=" << yesNo(cancel_requested)
     << " terminal_confirmed=" << yesNo(terminal)
     << " success=" << yesNo(success) << "\n";
  os << formatMissionProgress(mission, goal_repeats, goal_dist) << "\n";
  os << "Web: ws_clients=" << ws_clients << "/" << max_ws
     << " bind=" << bind_host << ":" << port << "\n";
  os << "DB: " << db_path << " (available=" << yesNo(db_available) << ")\n";
  return os.str();
}

inline std::string formatStopJson(const nlohmann::json & j)
{
  using namespace detail;
  bool stop_requested = false, cancel_requested = false, revoke_ok = false;
  bool service_ready = false, timeout = false, terminal = false, robot_link = false;
  getBool(j, "stop_requested", stop_requested);
  getBool(j, "cancel_requested", cancel_requested);
  getBool(j, "revoke_ok", revoke_ok);
  getBool(j, "revoke_service_ready", service_ready);
  getBool(j, "revoke_timeout", timeout);
  getBool(j, "terminal_confirmed", terminal);
  getBool(j, "robot_link", robot_link);

  std::string cancel_message, revoke_message, mission_state, note;
  getStr(j, "cancel_message", cancel_message);
  getStr(j, "revoke_message", revoke_message);
  getStr(j, "mission_state", mission_state);
  getStr(j, "note", note);

  std::ostringstream os;
  os << "急停请求: " << (stop_requested ? "已发出" : "未发出") << "\n";
  os << "cancel_requested=" << yesNo(cancel_requested);
  if (!cancel_message.empty()) {
    os << " (" << cancel_message << ")";
  }
  os << "\n";
  os << "revoke_ok=" << yesNo(revoke_ok)
     << " service_ready=" << yesNo(service_ready)
     << " timeout=" << yesNo(timeout);
  if (!revoke_message.empty()) {
    os << " (" << revoke_message << ")";
  }
  os << "\n";
  os << "terminal_confirmed=" << yesNo(terminal)
     << " mission_state=" << mission_state
     << " robot_link=" << yesNo(robot_link) << "\n";
  if (!note.empty()) {
    os << "说明: " << note << "\n";
  }
  return os.str();
}

inline std::string formatStatsJson(const nlohmann::json & j)
{
  using namespace detail;
  const auto & stages = arrField(j, "stages");
  int last = 0, total = 0, succeeded = 0;
  getInt(j, "last", last);
  getInt(j, "total_runs", total);
  getInt(j, "succeeded_runs", succeeded);

  std::ostringstream os;
  os << "最近 " << last << " 轮：共 " << total << " 轮，成功 " << succeeded
     << " 轮（统计仅计成功轮）\n";
  if (stages.empty()) {
    os << "（没有成功轮次，暂无统计）\n";
    return os.str();
  }
  os << "阶段\t样本\t目标\t实测均值\tσ\t最大绝对误差\t平均用时\n";
  for (const auto & s : stages) {
    int stage_no = 0, count = 0;
    double target = 0.0, mean_actual = 0.0, stddev = 0.0, max_err = 0.0, mean_elapsed = 0.0;
    std::string name, unit = "m";
    getInt(s, "stage_no", stage_no);
    getInt(s, "count", count);
    getStr(s, "name", name);
    getStr(s, "unit", unit);
    getNum(s, "target", target);
    getNum(s, "mean_actual", mean_actual);
    getNum(s, "stddev", stddev);
    getNum(s, "max_abs_error", max_err);
    getNum(s, "mean_elapsed", mean_elapsed);
    os << stageLabel(stage_no, name) << "\t" << count << "\t"
       << displayValue(target, unit) << "\t"
       << displayValue(mean_actual, unit) << "\t"
       << displayValue(stddev, unit) << "\t"
       << displayValue(max_err, unit) << "\t"
       << fmtFixed(mean_elapsed, 2) << "s\n";
  }
  return os.str();
}

inline std::string statsToCsv(const nlohmann::json & j)
{
  using namespace detail;
  const auto & stages = arrField(j, "stages");
  std::ostringstream os;
  os << "stage_no,name,unit,count,target_value,mean_actual,stddev,max_abs_error,mean_elapsed_s\n";
  for (const auto & s : stages) {
    int stage_no = 0, count = 0;
    double target = 0.0, mean_actual = 0.0, stddev = 0.0, max_err = 0.0, mean_elapsed = 0.0;
    std::string name, unit = "m";
    getInt(s, "stage_no", stage_no);
    getInt(s, "count", count);
    getStr(s, "name", name);
    getStr(s, "unit", unit);
    getNum(s, "target", target);
    getNum(s, "mean_actual", mean_actual);
    getNum(s, "stddev", stddev);
    getNum(s, "max_abs_error", max_err);
    getNum(s, "mean_elapsed", mean_elapsed);
    os << stage_no << "," << csvQuote(name) << "," << csvQuote(unit) << ","
       << count << "," << fmtGeneral(target, 6) << ","
       << fmtGeneral(mean_actual, 6) << "," << fmtGeneral(stddev, 6) << ","
       << fmtGeneral(max_err, 6) << "," << fmtGeneral(mean_elapsed, 6) << "\n";
  }
  return os.str();
}

inline std::string formatMissionProgress(
  const nlohmann::json & mission, int fallback_repeats, double fallback_dist_m)
{
  using namespace detail;
  const auto & p = objField(mission, "progress");
  const auto & goal = objField(mission, "goal");

  int stage_no = 0, run_idx = 0, repeats = fallback_repeats;
  getInt(p, "stage_no", stage_no);
  if (stage_no <= 0) {
    return "进度: 等待阶段开始";
  }
  getInt(p, "run_idx", run_idx);
  if (!getInt(p, "repeats", repeats) || repeats <= 0) {
    repeats = fallback_repeats;
  }
  double dist = fallback_dist_m;
  if (!getNum(goal, "dist_m", dist) || dist <= 0.0) {
    dist = fallback_dist_m;
  }
  std::string stage_name;
  getStr(p, "stage_name", stage_name);
  double progress = 0.0, elapsed = 0.0;
  getNum(p, "progress", progress);
  getNum(p, "elapsed_s", elapsed);

  const double target = (stage_no <= 4) ? dist : (2.0 * kPi);
  const double percent = (target > 1e-9) ?
    std::max(0.0, std::min(100.0, progress / target * 100.0)) : 0.0;

  std::ostringstream os;
  os << "进度: [轮 " << run_idx << "/" << repeats << "] "
     << stageLabel(stage_no, stage_name) << " "
     << displayProgress(progress, stage_no) << " / "
     << displayProgress(target, stage_no) << " ("
     << fmtFixed(percent, 1) << "%) 用时 " << fmtFixed(elapsed, 2) << " s";
  return os.str();
}

int runWebCli(int argc, char ** argv);

}  // namespace carctl_web
}  // namespace car_host

#endif  // CAR_HOST__CARCTL_WEB_HPP_