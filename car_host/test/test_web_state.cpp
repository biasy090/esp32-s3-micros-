#include <gtest/gtest.h>

#include <string>

#include "car_host/web_state.hpp"

using car_host::web::CmdRequest;
using car_host::web::MissionRequest;

TEST(WebState, MissionDefaultsOnEmptyBody)
{
  const auto r = car_host::web::parseMissionRequest("");
  ASSERT_TRUE(r.ok) << r.field << ": " << r.message;
  EXPECT_EQ(r.value.repeats, 1);
  EXPECT_DOUBLE_EQ(r.value.dist_m, 0.5);
  EXPECT_DOUBLE_EQ(r.value.scale, 1.0);

  const auto r2 = car_host::web::parseMissionRequest("  \n\t ");
  EXPECT_TRUE(r2.ok);
}

TEST(WebState, MissionDefaultsOnEmptyObject)
{
  const auto r = car_host::web::parseMissionRequest("{}");
  ASSERT_TRUE(r.ok);
  EXPECT_EQ(r.value.repeats, 1);
  EXPECT_DOUBLE_EQ(r.value.dist_m, 0.5);
  EXPECT_DOUBLE_EQ(r.value.scale, 1.0);
}

TEST(WebState, MissionValid)
{
  const auto r = car_host::web::parseMissionRequest(
    R"({"repeats":3,"dist_m":0.8,"scale":1.2})");
  ASSERT_TRUE(r.ok) << r.field << ": " << r.message;
  EXPECT_EQ(r.value.repeats, 3);
  EXPECT_DOUBLE_EQ(r.value.dist_m, 0.8);
  EXPECT_DOUBLE_EQ(r.value.scale, 1.2);
}

TEST(WebState, MissionRejectsBadFields)
{
  auto r = car_host::web::parseMissionRequest(R"({"repeats":0})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "repeats");

  r = car_host::web::parseMissionRequest(R"({"repeats":21})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "repeats");

  r = car_host::web::parseMissionRequest(R"({"repeats":1.5})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "repeats");

  r = car_host::web::parseMissionRequest(R"({"repeats":"3"})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "repeats");

  r = car_host::web::parseMissionRequest(R"({"dist_m":0.01})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "dist_m");

  r = car_host::web::parseMissionRequest(R"({"dist_m":2.01})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "dist_m");

  r = car_host::web::parseMissionRequest(R"({"scale":0.1})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "scale");

  r = car_host::web::parseMissionRequest(R"({"scale":2.1})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "scale");
}

TEST(WebState, MalformedBodyRejected)
{
  auto r = car_host::web::parseMissionRequest("{not-json");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "body");

  r = car_host::web::parseMissionRequest("[1,2,3]");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "body");

  const std::string huge(car_host::web::kMaxBodyBytes + 1, ' ');
  r = car_host::web::parseMissionRequest(huge);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "body");
}

TEST(WebState, CmdValidAndDefaults)
{
  auto r = car_host::web::parseCmdRequest("{}");
  ASSERT_TRUE(r.ok);
  EXPECT_DOUBLE_EQ(r.value.vx, 0.0);
  EXPECT_DOUBLE_EQ(r.value.vy, 0.0);
  EXPECT_DOUBLE_EQ(r.value.wz, 0.0);
  EXPECT_EQ(r.value.lease_ms, 300);

  r = car_host::web::parseCmdRequest(
    R"({"vx":0.2,"vy":-0.3,"wz":0.8,"lease_ms":500})");
  ASSERT_TRUE(r.ok) << r.field << ": " << r.message;
  EXPECT_DOUBLE_EQ(r.value.vx, 0.2);
  EXPECT_DOUBLE_EQ(r.value.vy, -0.3);
  EXPECT_DOUBLE_EQ(r.value.wz, 0.8);
  EXPECT_EQ(r.value.lease_ms, 500);
}

TEST(WebState, CmdRejectsOutOfRange)
{
  auto r = car_host::web::parseCmdRequest(R"({"vx":0.61})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "vx");

  r = car_host::web::parseCmdRequest(R"({"vy":-0.61})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "vy");

  r = car_host::web::parseCmdRequest(R"({"wz":2.1})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "wz");

  r = car_host::web::parseCmdRequest(R"({"lease_ms":99})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "lease_ms");

  r = car_host::web::parseCmdRequest(R"({"lease_ms":1001})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "lease_ms");

  r = car_host::web::parseCmdRequest(R"({"vx":"fast"})");
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.field, "vx");
}

TEST(WebState, QueryParsing)
{
  int out = -1;
  EXPECT_TRUE(car_host::web::parseBoundedInt("", 20, 1, 100, out));
  EXPECT_EQ(out, 20);
  EXPECT_TRUE(car_host::web::parseBoundedInt(" 7 ", 20, 1, 100, out));
  EXPECT_EQ(out, 7);
  EXPECT_FALSE(car_host::web::parseBoundedInt("0", 20, 1, 100, out));
  EXPECT_FALSE(car_host::web::parseBoundedInt("101", 20, 1, 100, out));
  EXPECT_FALSE(car_host::web::parseBoundedInt("2x", 20, 1, 100, out));
  EXPECT_FALSE(car_host::web::parseBoundedInt("-1", 20, 1, 100, out));

  int64_t id = 0;
  EXPECT_TRUE(car_host::web::parsePositiveId("42", id));
  EXPECT_EQ(id, 42);
  EXPECT_FALSE(car_host::web::parsePositiveId("0", id));
  EXPECT_FALSE(car_host::web::parsePositiveId("4.2", id));
  EXPECT_FALSE(car_host::web::parsePositiveId("999999999999999999999", id));
}