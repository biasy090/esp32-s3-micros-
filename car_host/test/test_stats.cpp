#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "car_host/stats.hpp"

using car_host::StageStatSample;
using car_host::StageStats;

TEST(StatsTest, EmptyAndSingle)
{
  StageStats empty = car_host::computeStageStats({}, 0.5);
  EXPECT_EQ(empty.count, 0);
  EXPECT_DOUBLE_EQ(empty.mean_actual, 0.0);
  EXPECT_DOUBLE_EQ(empty.stddev, 0.0);
  EXPECT_DOUBLE_EQ(empty.max_abs_error, 0.0);

  const std::vector<StageStatSample> one{{0.52, 3.1}};
  StageStats s = car_host::computeStageStats(one, 0.5);
  EXPECT_EQ(s.count, 1);
  EXPECT_DOUBLE_EQ(s.mean_actual, 0.52);
  EXPECT_DOUBLE_EQ(s.stddev, 0.0);
  EXPECT_NEAR(s.max_abs_error, 0.02, 1e-12);
  EXPECT_DOUBLE_EQ(s.mean_elapsed, 3.1);
}

TEST(StatsTest, MeanStdAndMaxAbsError)
{
  const std::vector<StageStatSample> samples{
    {0.51, 3.2},
    {0.53, 3.4},
    {0.49, 3.0},
  };
  const StageStats s = car_host::computeStageStats(samples, 0.5);
  EXPECT_EQ(s.count, 3);
  EXPECT_NEAR(s.mean_actual, 0.51, 1e-12);
  EXPECT_NEAR(s.stddev, 0.02, 1e-12);
  EXPECT_NEAR(s.max_abs_error, 0.03, 1e-12);
  EXPECT_NEAR(s.mean_elapsed, 3.2, 1e-12);
}

TEST(StatsTest, WorksForRadianStage)
{
  const double target = 3.14159265358979323846;
  const std::vector<StageStatSample> samples{
    {target + 0.01, 9.0},
    {target - 0.02, 9.4},
  };
  const StageStats s = car_host::computeStageStats(samples, target);
  EXPECT_EQ(s.count, 2);
  EXPECT_NEAR(s.max_abs_error, 0.02, 1e-12);
  EXPECT_NEAR(s.mean_actual, target - 0.005, 1e-12);
}