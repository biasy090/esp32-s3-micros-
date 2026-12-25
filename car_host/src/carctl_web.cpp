#include "car_host/carctl_web.hpp"
#include "car_host/web_state.hpp"

#include "httplib.h"

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace car_host
{
namespace carctl_web
{

namespace
{

volatile std::sig_atomic_t g_interrupted = 0;

void handleSigint(int)
{
  g_interrupted = 1;
}

void printUsage(const char * argv0)
{
  std::printf(
    "用法:\n"
    "  %s web status [--url URL]\n"
    "  %s web run    [--repeats N] [--dist M] [--scale S] [--follow] [--timeout S] [--url URL]\n"
    "  %s web cancel [--url URL]\n"
    "  %s web stop   [--url URL]\n"
    "  %s web report [--last N] [--csv FILE] [--url URL]\n"
    "说明:\n"
    "  URL 默认 http://127.0.0.1:8080，也可用环境变量 CAR_WEB_URL；\n"
    "  web stop 只确认请求已发出，不宣称物理已停；\n"
    "  web run --follow 期间 Ctrl+C 会发送取消请求。\n",
    argv0, argv0, argv0, argv0, argv0);
}

std::string defaultUrl()
{
  const char * env = std::getenv("CAR_WEB_URL");
  if (env != nullptr && env[0] != '\0') {
    return std::string(env);
  }
  return "http://127.0.0.1:8080";
}

struct HttpResponse
{
  bool ok = false;
  int status = 0;
  std::string body;
  std::string error;
};

class WebClient
{
public:
  explicit WebClient(const BaseUrl & base)
  : label_(base.host + ":" + std::to_string(base.port)),
    cli_(base.host, base.port)
  {
    cli_.set_connection_timeout(2, 0);
    cli_.set_read_timeout(5, 0);
    cli_.set_write_timeout(3, 0);
  }

  HttpResponse get(const std::string & path)
  {
    auto result = cli_.Get(path);
    return convert(std::move(result));
  }

  HttpResponse post(const std::string & path, const std::string & body)
  {
    auto result = cli_.Post(path, body, "application/json");
    return convert(std::move(result));
  }

  HttpResponse postEmpty(const std::string & path)
  {
    auto result = cli_.Post(path, "", "application/json");
    return convert(std::move(result));
  }

  const std::string & label() const {return label_;}

private:
  HttpResponse convert(httplib::Result && result)
  {
    HttpResponse out;
    if (!result) {
      out.error = "无法连接 car_web（" + label_ + "）：" + httplib::to_string(result.error());
      return out;
    }
    out.ok = true;
    out.status = result->status;
    out.body = result->body;
    return out;
  }

  std::string label_;
  httplib::Client cli_;
};

bool parseJson(const HttpResponse & r, nlohmann::json & out, std::string & err)
{
  try {
    out = nlohmann::json::parse(r.body);
    return true;
  } catch (const std::exception & e) {
    err = std::string("返回内容不是合法 JSON：") + e.what();
    return false;
  }
}

void printHttpFailure(const HttpResponse & r)
{
  if (!r.ok) {
    std::fprintf(stderr, "%s\n", r.error.c_str());
    return;
  }
  std::string msg;
  std::string field;
  try {
    const auto j = nlohmann::json::parse(r.body);
    if (j.is_object()) {
      if (j.contains("message") && j["message"].is_string()) {
        msg = j["message"].get<std::string>();
      }
      if (j.contains("field") && j["field"].is_string()) {
        field = j["field"].get<std::string>();
      }
    }
  } catch (const std::exception &) {
    msg = r.body;
  }
  if (msg.empty()) {
    msg = r.body;
  }
  if (!field.empty()) {
    msg += " [field=" + field + "]";
  }
  std::fprintf(stderr, "HTTP %d：%s\n", r.status, msg.c_str());
}

bool expectHttp200(const HttpResponse & r, nlohmann::json & j)
{
  if (!r.ok || r.status != 200) {
    printHttpFailure(r);
    return false;
  }
  std::string err;
  if (!parseJson(r, j, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return false;
  }
  return true;
}

bool parseUrlOnly(int argc, char ** argv, int start, std::string & url, std::string & err)
{
  for (int i = start; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--url") {
      if (i + 1 >= argc) {
        err = "--url 缺少参数值";
        return false;
      }
      url = argv[++i];
    } else {
      err = "未知参数：" + arg;
      return false;
    }
  }
  return true;
}

bool makeClient(
  const std::string & url, std::unique_ptr<WebClient> & client, std::string & err)
{
  BaseUrl base;
  if (!parseBaseUrl(url, base, err)) {
    return false;
  }
  client = std::make_unique<WebClient>(base);
  return true;
}

int cmdStatus(const std::string & url)
{
  std::unique_ptr<WebClient> cli;
  std::string err;
  if (!makeClient(url, cli, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  const auto r = cli->get("/api/status");
  nlohmann::json j;
  if (!expectHttp200(r, j)) {
    return 1;
  }
  const std::string out = formatStatusJson(j);
  std::fputs(out.c_str(), stdout);
  return 0;
}

int cmdStop(const std::string & url)
{
  std::unique_ptr<WebClient> cli;
  std::string err;
  if (!makeClient(url, cli, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  const auto r = cli->postEmpty("/api/stop");
  nlohmann::json j;
  if (!expectHttp200(r, j)) {
    return 1;
  }
  const std::string out = formatStopJson(j);
  std::fputs(out.c_str(), stdout);
  return 0;
}

int cmdCancel(const std::string & url)
{
  std::unique_ptr<WebClient> cli;
  std::string err;
  if (!makeClient(url, cli, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  const auto r = cli->postEmpty("/api/mission/cancel");
  if (!r.ok) {
    printHttpFailure(r);
    return 1;
  }
  nlohmann::json j;
  if (r.status != 202) {
    printHttpFailure(r);
    return 1;
  }
  std::string parse_err;
  if (!parseJson(r, j, parse_err)) {
    std::fprintf(stderr, "%s\n", parse_err.c_str());
    return 1;
  }
  std::string msg;
  if (j.contains("message") && j["message"].is_string()) {
    msg = j["message"].get<std::string>();
  }
  std::string state;
  if (j.contains("mission") && j["mission"].is_object() &&
    j["mission"].contains("state") && j["mission"]["state"].is_string())
  {
    state = j["mission"]["state"].get<std::string>();
  }
  std::printf("取消请求已受理：%s\n", msg.empty() ? "cancel requested" : msg.c_str());
  if (!state.empty()) {
    std::printf("mission_state=%s（取消已发，不代表已停；用 web status 查看终态）\n", state.c_str());
  }
  return 0;
}

int cmdReport(int argc, char ** argv)
{
  int last = 20;
  std::string csv_path;
  std::string url = defaultUrl();

  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    auto needValue = [&](const char * name) -> const char * {
        if (i + 1 >= argc) {
          std::fprintf(stderr, "%s 缺少参数值\n", name);
          std::exit(2);
        }
        return argv[++i];
      };
    if (arg == "--last") {
      last = std::atoi(needValue("--last"));
    } else if (arg == "--csv") {
      csv_path = needValue("--csv");
    } else if (arg == "--url") {
      url = needValue("--url");
    } else {
      std::fprintf(stderr, "未知参数：%s\n", arg.c_str());
      return 2;
    }
  }
  if (last < 1 || last > 100) {
    std::fprintf(stderr, "--last 必须是 1..100 的整数\n");
    return 2;
  }

  std::unique_ptr<WebClient> cli;
  std::string err;
  if (!makeClient(url, cli, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  const auto r = cli->get("/api/stats?last=" + std::to_string(last));
  nlohmann::json j;
  if (!expectHttp200(r, j)) {
    return 1;
  }
  const std::string out = formatStatsJson(j);
  std::fputs(out.c_str(), stdout);

  if (!csv_path.empty()) {
    std::ofstream file(csv_path, std::ios::out | std::ios::trunc);
    if (!file) {
      std::fprintf(stderr, "无法写入 CSV：%s\n", csv_path.c_str());
      return 1;
    }
    file << statsToCsv(j);
    file.close();
    if (!file) {
      std::fprintf(stderr, "写入 CSV 失败：%s\n", csv_path.c_str());
      return 1;
    }
    std::printf("CSV 已写入：%s\n", csv_path.c_str());
  }
  return 0;
}

int waitForMission(
  WebClient & cli, int fallback_repeats, double fallback_dist, double timeout_s)
{
  g_interrupted = 0;
  std::signal(SIGINT, handleSigint);

  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::milliseconds(
    static_cast<int64_t>(std::max(0.1, timeout_s) * 1000.0));
  auto last_print = start - std::chrono::seconds(2);
  std::string last_key;
  bool first = true;

  while (true) {
    if (g_interrupted) {
      const auto cr = cli.postEmpty("/api/mission/cancel");
      std::printf("\n收到 Ctrl+C，已发送取消请求");
      if (cr.ok && cr.status == 202) {
        std::string msg;
        try {
          const auto cj = nlohmann::json::parse(cr.body);
          if (cj.contains("message") && cj["message"].is_string()) {
            msg = cj["message"].get<std::string>();
          }
        } catch (const std::exception &) {
        }
        std::printf("：%s\n", msg.empty() ? "cancel requested" : msg.c_str());
      } else {
        std::printf("（取消请求未确认，可稍后用 carctl web status 或 web stop 检查）\n");
      }
      return 130;
    }

    const auto r = cli.get("/api/status");
    if (r.ok && r.status == 200) {
      nlohmann::json j;
      std::string err;
      if (parseJson(r, j, err) && j.is_object()) {
        nlohmann::json mission = nlohmann::json::object();
        if (j.contains("mission") && j["mission"].is_object()) {
          mission = j["mission"];
        }
        std::string state = "unknown";
        if (mission.contains("state") && mission["state"].is_string()) {
          state = mission["state"].get<std::string>();
        }
        int stage_no = 0;
        std::string stage_name;
        if (mission.contains("progress") && mission["progress"].is_object()) {
          const auto & p = mission["progress"];
          if (p.contains("stage_no") && p["stage_no"].is_number()) {
            stage_no = static_cast<int>(p["stage_no"].get<double>());
          }
          if (p.contains("stage_name") && p["stage_name"].is_string()) {
            stage_name = p["stage_name"].get<std::string>();
          }
        }
        const std::string key = state + "|" + std::to_string(stage_no) + "|" + stage_name;
        const auto now = std::chrono::steady_clock::now();
        const bool due = first ||
          (key != last_key) ||
          (now - last_print >= std::chrono::seconds(1));
        if (due) {
          const std::string progress =
            formatMissionProgress(mission, fallback_repeats, fallback_dist);
          std::printf("[state=%s] %s\n", state.c_str(), progress.c_str());
          std::fflush(stdout);
          last_key = key;
          last_print = now;
          first = false;
        }

        if (state == "terminated") {
          bool success = false, terminal = false;
          if (mission.contains("success") && mission["success"].is_boolean()) {
            success = mission["success"].get<bool>();
          }
          if (mission.contains("terminal_confirmed") &&
            mission["terminal_confirmed"].is_boolean())
          {
            terminal = mission["terminal_confirmed"].get<bool>();
          }
          std::string summary, error;
          if (mission.contains("summary") && mission["summary"].is_string()) {
            summary = mission["summary"].get<std::string>();
          }
          if (mission.contains("error") && mission["error"].is_string()) {
            error = mission["error"].get<std::string>();
          }
          std::printf(
            "任务终态：success=%s terminal_confirmed=%s\n",
            success ? "true" : "false", terminal ? "true" : "false");
          if (!summary.empty()) {
            std::fputs(summary.c_str(), stdout);
            if (summary.back() != '\n') {
              std::fputc('\n', stdout);
            }
          }
          if (!error.empty()) {
            std::printf("error: %s\n", error.c_str());
          }
          std::fflush(stdout);
          return (success && terminal) ? 0 : 1;
        }
        if (state == "cancel_unconfirmed") {
          std::string error;
          if (mission.contains("error") && mission["error"].is_string()) {
            error = mission["error"].get<std::string>();
          }
          std::printf("取消未确认终态：%s\n", error.empty() ? "cancel_unconfirmed" : error.c_str());
          return 1;
        }
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      const auto cr = cli.postEmpty("/api/mission/cancel");
      std::printf(
        "等待任务终态超时（%.1fs），已发送取消请求%s\n",
        timeout_s, (cr.ok && cr.status == 202) ? "" : "（未确认）");
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
  }
}

int cmdRun(int argc, char ** argv)
{
  int repeats = 1;
  double dist_m = 0.5;
  double scale = 1.0;
  double timeout_s = 900.0;
  bool follow = false;
  std::string url = defaultUrl();

  for (int i = 3; i < argc; ++i) {
    const std::string arg = argv[i];
    auto needValue = [&](const char * name) -> const char * {
        if (i + 1 >= argc) {
          std::fprintf(stderr, "%s 缺少参数值\n", name);
          std::exit(2);
        }
        return argv[++i];
      };
    if (arg == "--repeats") {
      repeats = std::atoi(needValue("--repeats"));
    } else if (arg == "--dist") {
      dist_m = std::atof(needValue("--dist"));
    } else if (arg == "--scale") {
      scale = std::atof(needValue("--scale"));
    } else if (arg == "--timeout") {
      timeout_s = std::atof(needValue("--timeout"));
    } else if (arg == "--follow") {
      follow = true;
    } else if (arg == "--url") {
      url = needValue("--url");
    } else {
      std::fprintf(stderr, "未知参数：%s\n", arg.c_str());
      return 2;
    }
  }
  if (timeout_s <= 0.0) {
    std::fprintf(stderr, "--timeout 必须大于 0\n");
    return 2;
  }

  nlohmann::json req;
  req["repeats"] = repeats;
  req["dist_m"] = dist_m;
  req["scale"] = scale;
  const auto parsed = car_host::web::parseMissionRequest(req.dump());
  if (!parsed.ok) {
    std::fprintf(
      stderr, "参数错误（%s）：%s\n",
      parsed.field.c_str(), parsed.message.c_str());
    return 2;
  }

  std::unique_ptr<WebClient> cli;
  std::string err;
  if (!makeClient(url, cli, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  const auto r = cli->post("/api/mission", req.dump());
  if (!r.ok || r.status != 202) {
    printHttpFailure(r);
    return 1;
  }
  nlohmann::json j;
  if (parseJson(r, j, err)) {
    std::string msg;
    if (j.contains("message") && j["message"].is_string()) {
      msg = j["message"].get<std::string>();
    }
    std::printf("任务已提交：%s\n", msg.empty() ? "accepted" : msg.c_str());
  } else {
    std::printf("任务已提交（202）\n");
  }
  if (!follow) {
    std::printf("提示：加 --follow 可等待终态并打印进度；或稍后执行 carctl web status\n");
    return 0;
  }
  return waitForMission(*cli, parsed.value.repeats, parsed.value.dist_m, timeout_s);
}

}  // namespace

int runWebCli(int argc, char ** argv)
{
  if (argc < 3) {
    printUsage(argv[0]);
    return 2;
  }
  const std::string sub = argv[2];
  if (sub == "-h" || sub == "--help") {
    printUsage(argv[0]);
    return 0;
  }

  std::string url = defaultUrl();
  if (sub == "status" || sub == "stop" || sub == "cancel") {
    std::string err;
    if (!parseUrlOnly(argc, argv, 3, url, err)) {
      std::fprintf(stderr, "%s\n", err.c_str());
      return 2;
    }
    if (sub == "status") {
      return cmdStatus(url);
    }
    if (sub == "stop") {
      return cmdStop(url);
    }
    return cmdCancel(url);
  }
  if (sub == "run") {
    return cmdRun(argc, argv);
  }
  if (sub == "report") {
    return cmdReport(argc, argv);
  }
  std::fprintf(stderr, "未知 web 子命令：%s\n", sub.c_str());
  printUsage(argv[0]);
  return 2;
}

}  // namespace carctl_web
}  // namespace car_host