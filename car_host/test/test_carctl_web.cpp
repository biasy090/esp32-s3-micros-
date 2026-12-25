#include <gtest/gtest.h>

#include <string>

#include <nlohmann/json.hpp>

#include "car_host/carctl_web.hpp"

namespace
{

using car_host::carctl_web::BaseUrl;
using car_host::carctl_web::parseBaseUrl;

}  // namespace

TEST(CarctlWeb, ParseBaseUrl)
{
  BaseUrl url;
  std::string err;
  ASSERT_TRUE(parseBaseUrl("http://127.0.0.1:8080", url, err)) << err;
  EXPECT_EQ(url.host, "127.0.0.1");
  EXPECT_EQ(url.port, 8080);

  ASSERT_TRUE(parseBaseUrl("http://127.0.0.1:8080/", url, err)) << err;
  EXPECT_EQ(url.port, 8080);

  ASSERT_TRUE(parseBaseUrl("http://localhost", url, err)) << err;
  EXPECT_EQ(url.host, "localhost");
  EXPECT_EQ(url.port, 80);

  EXPECT_FALSE(parseBaseUrl("https://127.0.0.1:8080", url, err));
  EXPECT_FALSE(err.empty());

  EXPECT_FALSE(parseBaseUrl("127.0.0.1:8080", url, err));
  EXPECT_FALSE(parseBaseUrl("http://", url, err));
  EXPECT_FALSE(parseBaseUrl("http://127.0.0.1:0", url, err));
  EXPECT_FALSE(parseBaseUrl("http://127.0.0.1:70000", url, err));
  EXPECT_FALSE(parseBaseUrl("http://127.0.0.1:abc", url, err));
  EXPECT_FALSE(parseBaseUrl("http://127.0.0.1:8080/api", url, err));
}

TEST(CarctlWeb, FormatStatusJson)
{
  const auto j = nlohmann::json::parse(R"({
    "robot_link": true,
    "telemetry": {
      "odom": {"seen": true, "x": 0.012, "y": -0.003, "yaw": 0.00366,
               "vx": 0.0, "vy": 0.0, "wz": 0.0, "age_ms": 25, "hz": 10.0},
      "status": {"seen": true, "value": 0, "fault": false,
                 "low_battery": false, "age_ms": 350},
      "battery": {"seen": true, "voltage": 7.4, "age_ms": 900}
    },
    "mission": {
      "state": "running", "accepted": true, "cancel_requested": false,
      "terminal_confirmed": false, "success": false,
      "goal": {"repeats": 1, "dist_m": 0.2, "scale": 1.0},
      "progress": {"run_idx": 1, "repeats": 1, "stage_no": 2,
                   "stage_name": "左横移", "progress": 0.15, "elapsed_s": 1.2}
    },
    "web": {"ws_clients": 1, "max_ws_clients": 4,
            "bind_host": "127.0.0.1", "port": 8080},
    "db": {"path": "/tmp/x.db", "available": true}
  })");

  const std::string out = car_host::carctl_web::formatStatusJson(j);
  EXPECT_NE(out.find("car_web↔机器人 在线"), std::string::npos);
  EXPECT_NE(out.find("odom 10.0 Hz, age 25 ms"), std::string::npos);
  EXPECT_NE(out.find("电池=7.40 V"), std::string::npos);
  EXPECT_NE(out.find("state=running"), std::string::npos);
  EXPECT_NE(out.find("S2 左横移"), std::string::npos);
  EXPECT_NE(out.find("0.150 m / 0.200 m (75.0%)"), std::string::npos);
  EXPECT_NE(out.find("ws_clients=1/4"), std::string::npos);
  EXPECT_NE(out.find("bind=127.0.0.1:8080"), std::string::npos);
}

TEST(CarctlWeb, FormatStatsAndCsv)
{
  const auto j = nlohmann::json::parse(R"({
    "last": 20, "total_runs": 4, "succeeded_runs": 3,
    "stages": [
      {"stage_no": 1, "name": "前移", "unit": "m", "count": 3,
       "target": 0.2, "mean_actual": 0.21, "stddev": 0.005,
       "max_abs_error": 0.02, "mean_elapsed": 1.65},
      {"stage_no": 5, "name": "原地左转", "unit": "rad", "count": 3,
       "target": 6.283185, "mean_actual": 6.30, "stddev": 0.02,
       "max_abs_error": 0.05, "mean_elapsed": 6.72}
    ]
  })");

  const std::string out = car_host::carctl_web::formatStatsJson(j);
  EXPECT_NE(out.find("最近 20 轮：共 4 轮，成功 3 轮"), std::string::npos);
  EXPECT_NE(out.find("S1 前移"), std::string::npos);
  EXPECT_NE(out.find("0.210 m"), std::string::npos);
  EXPECT_NE(out.find("360.0°"), std::string::npos);

  const std::string csv = car_host::carctl_web::statsToCsv(j);
  EXPECT_NE(csv.find(
    "stage_no,name,unit,count,target_value,mean_actual,stddev,max_abs_error,mean_elapsed_s"),
    std::string::npos);
  EXPECT_NE(csv.find("1,\"前移\",\"m\",3,0.2,0.21,"), std::string::npos);
  EXPECT_NE(csv.find("5,\"原地左转\",\"rad\",3,6.28318,6.3,"), std::string::npos);

  const auto empty = nlohmann::json::parse(
    R"({"last": 20, "total_runs": 0, "succeeded_runs": 0, "stages": []})");
  EXPECT_NE(
    car_host::carctl_web::formatStatsJson(empty).find("没有成功轮次"),
    std::string::npos);
}

TEST(CarctlWeb, FormatStopJson)
{
  const auto j = nlohmann::json::parse(R"({
    "stop_requested": true,
    "cancel_requested": true,
    "cancel_message": "已发送取消请求",
    "revoke_ok": true,
    "revoke_service_ready": true,
    "revoke_timeout": false,
    "revoke_message": "已收回令牌",
    "terminal_confirmed": false,
    "mission_state": "cancel_requested",
    "robot_link": true,
    "note": "急停请求已发出；物理停止由网关租约与固件 300ms 看门狗兜底，未确认物理已停"
  })");

  const std::string out = car_host::carctl_web::formatStopJson(j);
  EXPECT_NE(out.find("急停请求: 已发出"), std::string::npos);
  EXPECT_NE(out.find("cancel_requested=是"), std::string::npos);
  EXPECT_NE(out.find("revoke_ok=是"), std::string::npos);
  EXPECT_NE(out.find("terminal_confirmed=否"), std::string::npos);
  EXPECT_NE(out.find("mission_state=cancel_requested"), std::string::npos);
  EXPECT_NE(out.find("未确认物理已停"), std::string::npos);
}

TEST(CarctlWeb, FormatMissionProgress)
{
  const auto j = nlohmann::json::parse(R"({
    "goal": {"repeats": 1, "dist_m": 0.2, "scale": 1.0},
    "progress": {"run_idx": 1, "repeats": 1, "stage_no": 5,
                 "stage_name": "原地左转", "progress": 3.141592653589793,
                 "elapsed_s": 2.0}
  })");
  const std::string out = car_host::carctl_web::formatMissionProgress(j, 1, 0.2);
  EXPECT_NE(out.find("[轮 1/1] S5 原地左转"), std::string::npos);
  EXPECT_NE(out.find("180.0° / 360.0° (50.0%)"), std::string::npos);
  EXPECT_NE(out.find("用时 2.00 s"), std::string::npos);

  const auto idle = nlohmann::json::parse(R"({"progress": {"stage_no": 0}})");
  EXPECT_NE(
    car_host::carctl_web::formatMissionProgress(idle, 1, 0.2).find("等待阶段开始"),
    std::string::npos);

  const auto prefixed = nlohmann::json::parse(R"({
    "goal": {"repeats": 1, "dist_m": 0.2, "scale": 1.0},
    "progress": {"run_idx": 1, "repeats": 1, "stage_no": 1,
                 "stage_name": "S1 前移", "progress": 0.05, "elapsed_s": 0.5}
  })");
  const std::string line =
    car_host::carctl_web::formatMissionProgress(prefixed, 1, 0.2);
  EXPECT_NE(line.find("S1 前移"), std::string::npos);
  EXPECT_EQ(line.find("S1 S1"), std::string::npos);
}