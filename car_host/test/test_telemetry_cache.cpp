#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "car_host/live_frame.hpp"
#include "car_host/telemetry_cache.hpp"

TEST(TelemetryCache, InitiallyUnseenAndOffline)
{
  car_host::TelemetryCache cache(500);
  const auto s = cache.snapshot(1000);
  EXPECT_FALSE(s.odom_seen);
  EXPECT_FALSE(s.status_seen);
  EXPECT_FALSE(s.battery_seen);
  EXPECT_FALSE(s.robot_link);
  EXPECT_EQ(s.odom_age_ms, -1);
  EXPECT_EQ(s.status_age_ms, -1);
  EXPECT_EQ(s.battery_age_ms, -1);
}

TEST(TelemetryCache, OdomUpdatesFreshnessAndRate)
{
  car_host::TelemetryCache cache(500);
  cache.updateOdom(1.0, 2.0, 0.3, 0.1, -0.1, 0.2, 1000);
  auto s = cache.snapshot(1050);
  ASSERT_TRUE(s.odom_seen);
  EXPECT_DOUBLE_EQ(s.x, 1.0);
  EXPECT_DOUBLE_EQ(s.y, 2.0);
  EXPECT_DOUBLE_EQ(s.yaw, 0.3);
  EXPECT_DOUBLE_EQ(s.vx, 0.1);
  EXPECT_DOUBLE_EQ(s.vy, -0.1);
  EXPECT_DOUBLE_EQ(s.wz, 0.2);
  EXPECT_EQ(s.odom_age_ms, 50);
  EXPECT_TRUE(s.robot_link);
  EXPECT_EQ(s.odom_count, 1u);

  cache.updateOdom(1.1, 2.0, 0.3, 0.1, 0.0, 0.0, 1100);
  cache.updateOdom(1.2, 2.0, 0.3, 0.1, 0.0, 0.0, 1200);
  s = cache.snapshot(1250);
  EXPECT_EQ(s.odom_count, 3u);
  EXPECT_NEAR(s.odom_hz, 10.0, 0.1);
  EXPECT_TRUE(s.odom_fresh);
  EXPECT_TRUE(s.robot_link);
  EXPECT_EQ(s.odom_age_ms, 50);
}

TEST(TelemetryCache, OdomBecomesStale)
{
  car_host::TelemetryCache cache(500);
  cache.updateOdom(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1000);
  EXPECT_TRUE(cache.snapshot(1500).robot_link);
  auto s = cache.snapshot(1501);
  EXPECT_FALSE(s.odom_fresh);
  EXPECT_FALSE(s.robot_link);
  EXPECT_EQ(s.odom_age_ms, 501);
}

TEST(TelemetryCache, StatusBitsAndBatteryFreshness)
{
  car_host::TelemetryCache cache(500, 3000, 5000);
  cache.updateStatus(1, 1000);
  cache.updateBattery(7.42, 1000);
  auto s = cache.snapshot(2000);
  ASSERT_TRUE(s.status_seen);
  ASSERT_TRUE(s.battery_seen);
  EXPECT_EQ(s.status_value, 1);
  EXPECT_TRUE(s.low_battery);
  EXPECT_FALSE(s.fault);
  EXPECT_TRUE(s.status_fresh);
  EXPECT_TRUE(s.battery_fresh);
  EXPECT_DOUBLE_EQ(s.battery_v, 7.42);
  EXPECT_FALSE(s.robot_link);

  cache.updateStatus(2, 2100);
  s = cache.snapshot(2200);
  EXPECT_TRUE(s.fault);
  EXPECT_FALSE(s.low_battery);
  EXPECT_FALSE(s.odom_seen);

  s = cache.snapshot(5101);
  EXPECT_FALSE(s.status_fresh);
  EXPECT_TRUE(s.battery_fresh);
  s = cache.snapshot(7101);
  EXPECT_FALSE(s.battery_fresh);
}

TEST(TelemetryCache, SnapshotIsACopy)
{
  car_host::TelemetryCache cache;
  cache.updateOdom(1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 100);
  const auto before = cache.snapshot(100);
  cache.updateOdom(9.0, 9.0, 1.0, 1.0, 1.0, 1.0, 200);
  EXPECT_DOUBLE_EQ(before.x, 1.0);
  EXPECT_DOUBLE_EQ(before.y, 1.0);
  const auto after = cache.snapshot(200);
  EXPECT_DOUBLE_EQ(after.x, 9.0);
}

TEST(LiveFrameSlot, PublishesLatestAndSkipsOldFrames)
{
  car_host::LiveFrameSlot slot;
  auto f = slot.latest();
  EXPECT_EQ(f.seq, 0u);
  EXPECT_FALSE(f.json);

  slot.publish("one");
  f = slot.latest();
  EXPECT_EQ(f.seq, 1u);
  ASSERT_TRUE(f.json);
  EXPECT_EQ(*f.json, "one");

  auto first = f;
  slot.publish("two");
  slot.publish("three");
  f = slot.latest();
  EXPECT_EQ(f.seq, 3u);
  EXPECT_EQ(*f.json, "three");
  EXPECT_EQ(*first.json, "one");
  EXPECT_EQ(first.seq, 1u);
}