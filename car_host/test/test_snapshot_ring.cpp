#include <gtest/gtest.h>

#include <cstdint>

#include "car_host/snapshot_ring.hpp"

using car_host::SnapshotRing;
using car_host::TelemetrySample;

TEST(SnapshotRing, RetainsLatestInOrderAfterWrap)
{
  SnapshotRing ring(3);
  EXPECT_EQ(ring.capacity(), 3u);
  EXPECT_EQ(ring.size(), 0u);

  for (int i = 0; i < 5; ++i) {
    TelemetrySample s;
    s.t_ms = 1000 + i;
    s.x = static_cast<double>(i);
    ring.push(s);
  }
  EXPECT_EQ(ring.size(), 3u);
  const auto snap = ring.snapshot();
  ASSERT_EQ(snap.size(), 3u);
  EXPECT_EQ(snap[0].t_ms, 1002);
  EXPECT_EQ(snap[1].t_ms, 1003);
  EXPECT_EQ(snap[2].t_ms, 1004);
  EXPECT_DOUBLE_EQ(snap[2].x, 4.0);
}

TEST(SnapshotRing, ClearAndZeroCapacityTolerated)
{
  SnapshotRing ring(0);
  EXPECT_EQ(ring.capacity(), 1u);
  TelemetrySample s;
  s.t_ms = 7;
  ring.push(s);
  EXPECT_EQ(ring.size(), 1u);
  ring.clear();
  EXPECT_EQ(ring.size(), 0u);
  EXPECT_TRUE(ring.snapshot().empty());
}