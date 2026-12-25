#include <gtest/gtest.h>

#include <cmath>

#include "car_host/mission_math.hpp"

using car_host::Pose2D;
using car_host::StageKind;
using car_host::StageProgress;

namespace
{
constexpr double kDeg = car_host::kPi / 180.0;
}

TEST(MissionMathTest, WrapPi)
{
  EXPECT_NEAR(car_host::wrapPi(0.5), 0.5, 1e-12);
  EXPECT_NEAR(car_host::wrapPi(car_host::kPi + 0.1), -car_host::kPi + 0.1, 1e-12);
  EXPECT_NEAR(car_host::wrapPi(-car_host::kPi - 0.1), car_host::kPi - 0.1, 1e-12);
}

TEST(MissionMathTest, ForwardAndLateralAtYawZero)
{
  StageProgress acc;
  Pose2D last{0.0, 0.0, 0.0};
  car_host::integratePoseStep(acc, last, Pose2D{0.1, 0.0, 0.0});
  car_host::integratePoseStep(acc, last, Pose2D{0.25, 0.0, 0.0});
  EXPECT_NEAR(acc.fwd, 0.25, 1e-12);
  EXPECT_NEAR(acc.lat, 0.0, 1e-12);
  EXPECT_NEAR(acc.dyaw, 0.0, 1e-12);

  StageProgress acc_lat;
  Pose2D last_lat{0.0, 0.0, 0.0};
  car_host::integratePoseStep(acc_lat, last_lat, Pose2D{0.0, 0.12, 0.0});
  car_host::integratePoseStep(acc_lat, last_lat, Pose2D{0.0, 0.50, 0.0});
  EXPECT_NEAR(acc_lat.fwd, 0.0, 1e-12);
  EXPECT_NEAR(acc_lat.lat, 0.50, 1e-12);
}

TEST(MissionMathTest, BodyFrameRotation)
{
  // 车头朝 +y (yaw=90°)
  StageProgress acc;
  Pose2D last{0.0, 0.0, car_host::kPi / 2.0};
  // 世界 +x 走 0.5 → 车体右移 0.5 (lat = -0.5)
  car_host::integratePoseStep(acc, last, Pose2D{0.5, 0.0, car_host::kPi / 2.0});
  EXPECT_NEAR(acc.fwd, 0.0, 1e-9);
  EXPECT_NEAR(acc.lat, -0.5, 1e-9);

  StageProgress acc2;
  Pose2D last2{0.0, 0.0, car_host::kPi / 2.0};
  // 世界 +y 走 0.5 → 车体前进 0.5
  car_host::integratePoseStep(acc2, last2, Pose2D{0.0, 0.5, car_host::kPi / 2.0});
  EXPECT_NEAR(acc2.fwd, 0.5, 1e-9);
  EXPECT_NEAR(acc2.lat, 0.0, 1e-9);
}

TEST(MissionMathTest, ForwardBackwardLateralReached)
{
  StageProgress p;
  p.fwd = 0.5;
  EXPECT_TRUE(car_host::stageReached(StageKind::Forward, p, 0.5, 0.0, 0.0));
  EXPECT_FALSE(car_host::stageReached(StageKind::Forward, p, 0.51, 0.0, 0.0));

  p.fwd = -0.5;
  EXPECT_TRUE(car_host::stageReached(StageKind::Backward, p, 0.5, 0.0, 0.0));
  EXPECT_FALSE(car_host::stageReached(StageKind::Backward, p, 0.51, 0.0, 0.0));

  p.lat = 0.5;
  EXPECT_TRUE(car_host::stageReached(StageKind::Lateral, p, 0.5, 0.0, 0.0));
  EXPECT_FALSE(car_host::stageReached(StageKind::Lateral, p, 0.51, 0.0, 0.0));

  p.lat = -0.5;
  EXPECT_TRUE(car_host::stageReached(StageKind::LateralRight, p, 0.5, 0.0, 0.0));
  EXPECT_FALSE(car_host::stageReached(StageKind::LateralRight, p, 0.51, 0.0, 0.0));
  // 左移到 +0.5 不能触发右横移
  p.lat = 0.5;
  EXPECT_FALSE(car_host::stageReached(StageKind::LateralRight, p, 0.5, 0.0, 0.0));
}

TEST(MissionMathTest, TurnWithLead)
{
  StageProgress p;
  // 85° + 0.5 rad/s × 0.18 s (≈5.16°) = 90.16° ≥ 90° → 提前触发
  p.dyaw = 85.0 * kDeg;
  EXPECT_TRUE(car_host::stageReached(StageKind::Turn, p, 90.0 * kDeg, 0.5, 0.18));
  // 无提前量时 85° 不应触发
  EXPECT_FALSE(car_host::stageReached(StageKind::Turn, p, 90.0 * kDeg, 0.0, 0.18));
  // 负角速度不加提前量
  EXPECT_FALSE(car_host::stageReached(StageKind::Turn, p, 90.0 * kDeg, -0.5, 0.18));
  // 84° + 5.16° = 89.16° 仍不够
  p.dyaw = 84.0 * kDeg;
  EXPECT_FALSE(car_host::stageReached(StageKind::Turn, p, 90.0 * kDeg, 0.5, 0.18));
  // 刚好越过
  p.dyaw = 90.0 * kDeg;
  EXPECT_TRUE(car_host::stageReached(StageKind::Turn, p, 90.0 * kDeg, 0.0, 0.18));
}

TEST(MissionMathTest, RightTurnWithLead)
{
  StageProgress p;
  // 右转 360°：dyaw 为负，-dyaw 为正
  p.dyaw = -355.0 * kDeg;
  EXPECT_TRUE(car_host::stageReached(StageKind::TurnRight, p, 360.0 * kDeg, -0.5, 0.18));
  EXPECT_FALSE(car_host::stageReached(StageKind::TurnRight, p, 360.0 * kDeg, 0.0, 0.18));
  // 正角速度不能给右转加提前量
  EXPECT_FALSE(car_host::stageReached(StageKind::TurnRight, p, 360.0 * kDeg, +0.5, 0.18));
  // 右转不足 360°
  p.dyaw = -350.0 * kDeg;
  EXPECT_FALSE(car_host::stageReached(StageKind::TurnRight, p, 360.0 * kDeg, -0.5, 0.18));
  // 车在左转（dyaw 正）不应触发右转
  p.dyaw = 360.0 * kDeg;
  EXPECT_FALSE(car_host::stageReached(StageKind::TurnRight, p, 360.0 * kDeg, -0.5, 0.18));
}

TEST(MissionMathTest, YawWrapAcrossPi)
{
  StageProgress acc;
  Pose2D last{0.0, 0.0, 3.13};
  const Pose2D now{0.0, 0.0, -3.13};
  car_host::integratePoseStep(acc, last, now);
  // 从 +3.13 到 -3.13 实际是正向转过 0.023185 rad
  EXPECT_NEAR(acc.dyaw, 2.0 * car_host::kPi - 6.26, 1e-9);
  EXPECT_GT(acc.dyaw, 0.0);
}