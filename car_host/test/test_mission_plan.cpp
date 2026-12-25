#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "car_host/mission_plan.hpp"

using car_host::GoalParams;
using car_host::StageKind;
using car_host::StageProgress;
using car_host::StageResult;
using car_host::StageSpec;

TEST(MissionPlanTest, DefaultsAndClamp)
{
  const GoalParams gp = car_host::normalizeGoal(0, 0.0, 0.0);
  EXPECT_EQ(gp.repeats, 1);
  EXPECT_DOUBLE_EQ(gp.dist_m, 0.50);
  EXPECT_DOUBLE_EQ(gp.scale, 1.0);

  const GoalParams neg = car_host::normalizeGoal(-5, -1.0, -0.2);
  EXPECT_EQ(neg.repeats, 1);
  EXPECT_DOUBLE_EQ(neg.dist_m, 0.50);
  EXPECT_DOUBLE_EQ(neg.scale, 1.0);

  const GoalParams nan = car_host::normalizeGoal(3, std::nan(""), INFINITY);
  EXPECT_EQ(nan.repeats, 3);
  EXPECT_DOUBLE_EQ(nan.dist_m, 0.50);
  EXPECT_DOUBLE_EQ(nan.scale, 1.0);

  EXPECT_EQ(car_host::normalizeGoal(999, 0.8, 0.5).repeats, car_host::kMaxRepeats);
}

TEST(MissionPlanTest, SixStagesReturnToOrigin)
{
  const GoalParams gp = car_host::normalizeGoal(1, 0.5, 1.0);
  const auto stages = car_host::makeStages(gp);
  ASSERT_EQ(stages.size(), 6u);

  EXPECT_EQ(stages[0].name, "S1 前移");
  EXPECT_EQ(stages[0].kind, StageKind::Forward);
  EXPECT_DOUBLE_EQ(stages[0].vx, 0.20);
  EXPECT_DOUBLE_EQ(stages[0].target, 0.5);
  EXPECT_NEAR(stages[0].timeout_s, std::max(4.0, 0.5 / 0.2 * 2.5 + 3.0), 1e-12);

  EXPECT_EQ(stages[1].name, "S2 左横移");
  EXPECT_EQ(stages[1].kind, StageKind::Lateral);
  EXPECT_DOUBLE_EQ(stages[1].vy, 0.20);

  EXPECT_EQ(stages[2].name, "S3 右横移");
  EXPECT_EQ(stages[2].kind, StageKind::LateralRight);
  EXPECT_DOUBLE_EQ(stages[2].vy, -0.20);

  EXPECT_EQ(stages[3].name, "S4 后退");
  EXPECT_EQ(stages[3].kind, StageKind::Backward);
  EXPECT_DOUBLE_EQ(stages[3].vx, -0.20);

  EXPECT_EQ(stages[4].name, "S5 原地左转");
  EXPECT_EQ(stages[4].kind, StageKind::Turn);
  EXPECT_DOUBLE_EQ(stages[4].wz, 0.80);
  EXPECT_NEAR(stages[4].target, 2.0 * car_host::kPi, 1e-12);
  EXPECT_GE(stages[4].timeout_s, 6.0);

  EXPECT_EQ(stages[5].name, "S6 原地右转");
  EXPECT_EQ(stages[5].kind, StageKind::TurnRight);
  EXPECT_DOUBLE_EQ(stages[5].wz, -0.80);
  EXPECT_NEAR(stages[5].target, 2.0 * car_host::kPi, 1e-12);
  EXPECT_DOUBLE_EQ(stages[5].timeout_s, stages[4].timeout_s);

  // 前后、左右速度成对抵消：平移净位移为 0；左右自转方向相反。
  EXPECT_DOUBLE_EQ(stages[0].vx + stages[3].vx, 0.0);
  EXPECT_DOUBLE_EQ(stages[1].vy + stages[2].vy, 0.0);
  EXPECT_DOUBLE_EQ(stages[4].wz + stages[5].wz, 0.0);
}

TEST(MissionPlanTest, ScaleChangesSpeedsAndTimeout)
{
  const GoalParams gp = car_host::normalizeGoal(2, 0.8, 0.5);
  const auto stages = car_host::makeStages(gp);
  EXPECT_DOUBLE_EQ(stages[0].vx, 0.10);
  EXPECT_DOUBLE_EQ(stages[3].vx, -0.10);
  EXPECT_DOUBLE_EQ(stages[4].wz, 0.40);
  EXPECT_DOUBLE_EQ(stages[5].wz, -0.40);
  EXPECT_NEAR(stages[0].timeout_s, 0.8 / 0.10 * 2.5 + 3.0, 1e-12);
}

TEST(MissionPlanTest, FeedbackProgressAndActualText)
{
  StageProgress p;
  p.fwd = -0.507;
  p.lat = 0.507;
  p.dyaw = 364.4 * car_host::kPi / 180.0;

  EXPECT_DOUBLE_EQ(car_host::measuredTowardTarget(StageKind::Forward, p), -0.507);
  EXPECT_DOUBLE_EQ(car_host::measuredTowardTarget(StageKind::Backward, p), 0.507);
  EXPECT_DOUBLE_EQ(car_host::measuredTowardTarget(StageKind::Lateral, p), 0.507);
  EXPECT_NEAR(
    car_host::measuredTowardTarget(StageKind::Turn, p),
    364.4 * car_host::kPi / 180.0, 1e-12);

  EXPECT_EQ(car_host::formatActual(StageKind::Backward, p), "后退 0.507 m");
  EXPECT_EQ(car_host::formatActual(StageKind::Lateral, p), "左移 0.507 m");
  EXPECT_EQ(car_host::formatActual(StageKind::Turn, p), "左转 364.4°");

  StageProgress r;
  r.fwd = -0.507;
  r.lat = -0.512;
  r.dyaw = -361.7 * car_host::kPi / 180.0;
  EXPECT_DOUBLE_EQ(car_host::measuredTowardTarget(StageKind::LateralRight, r), 0.512);
  EXPECT_NEAR(
    car_host::measuredTowardTarget(StageKind::TurnRight, r),
    361.7 * car_host::kPi / 180.0, 1e-12);
  EXPECT_EQ(car_host::formatActual(StageKind::LateralRight, r), "右移 0.512 m");
  EXPECT_EQ(car_host::formatActual(StageKind::TurnRight, r), "右转 361.7°");

  StageProgress f;
  f.fwd = 0.519;
  EXPECT_EQ(car_host::formatActual(StageKind::Forward, f), "前进 0.519 m");
}

TEST(MissionPlanTest, SummaryFormatting)
{
  StageResult r;
  r.name = "S1 直行";
  r.target_desc = "前进 0.50 m";
  r.actual_desc = "前进 0.515 m";
  r.elapsed_s = 3.20;
  r.end_pose = car_host::Pose2D{-0.215, -0.499, -1.973};
  const std::string row = car_host::formatStageRow(r);
  EXPECT_NE(row.find("S1 直行"), std::string::npos);
  EXPECT_NE(row.find("前进 0.515 m"), std::string::npos);
  EXPECT_NE(row.find("3.20s"), std::string::npos);
  EXPECT_NE(row.find("-0.215"), std::string::npos);

  const std::string header = car_host::formatSummaryHeader(1, 2);
  EXPECT_NE(header.find("第 1/2 轮"), std::string::npos);
  const std::string pose = car_host::formatFinalPose(r.end_pose);
  EXPECT_NE(pose.find("最终位姿"), std::string::npos);
}