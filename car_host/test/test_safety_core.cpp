#include <gtest/gtest.h>

#include <limits>

#include "car_host/safety_core.hpp"

using car_host::ControlSource;
using car_host::SafetyCore;
using car_host::SafetyParams;
using car_host::StopReason;
using car_host::VelocityCmd;

TEST(SafetyCoreTest, ZeroWithoutOdomOrToken)
{
  SafetyCore core;
  auto out = core.tick(1.0);
  EXPECT_EQ(out.reason, StopReason::OdomStale);
  EXPECT_FALSE(out.moving());
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);

  core.onOdom(1.0);
  out = core.tick(1.1);
  EXPECT_EQ(out.reason, StopReason::NoToken);
}

TEST(SafetyCoreTest, PassesCommandWhileFresh)
{
  SafetyCore core;
  core.onOdom(1.0);
  ASSERT_TRUE(core.grantToken(ControlSource::Manual, 1.1));
  ASSERT_TRUE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.2, 0.0, 0.0}, 0.2, 1.1));

  auto out = core.tick(1.2);
  EXPECT_TRUE(out.moving());
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.2);
  EXPECT_DOUBLE_EQ(out.cmd.vy, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd.wz, 0.0);

  // 避免踩在 0.3s 超时边界上（浮点 1.3-1.0=0.30000000000000004）
  EXPECT_TRUE(core.tick(1.29).moving());
}

TEST(SafetyCoreTest, OdomStaleStopsAndRecovers)
{
  SafetyCore core;  // odom_timeout = 0.3s
  core.onOdom(1.0);
  ASSERT_TRUE(core.grantToken(ControlSource::Manual, 1.1));
  ASSERT_TRUE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.2, 0.0, 0.0}, 0.5, 1.1));
  EXPECT_TRUE(core.tick(1.2).moving());

  // 距离上次 odom 0.35s > 0.3s → 零速（此时令牌 1.4 到期、指令 1.6 到期，都还有效）
  auto out = core.tick(1.35);
  EXPECT_EQ(out.reason, StopReason::OdomStale);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);

  // odom 恢复后，令牌/指令仍在租约内可恢复输出
  core.onOdom(1.35);
  EXPECT_TRUE(core.tick(1.36).moving());
}

TEST(SafetyCoreTest, FaultLatchesUntilExplicitClear)
{
  SafetyCore core;
  core.onOdom(2.0);
  ASSERT_TRUE(core.grantToken(ControlSource::Manual, 2.0));
  ASSERT_TRUE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.15, 0.0, 0.0}, 0.5, 2.0));
  EXPECT_TRUE(core.tick(2.05).moving());

  core.onFault(true);
  auto out = core.tick(2.1);
  EXPECT_EQ(out.reason, StopReason::FaultLatched);
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.0);

  // 固件 fault 位清零也不会自动解除网关锁存
  core.onFault(false);
  EXPECT_EQ(core.tick(2.12).reason, StopReason::FaultLatched);
  EXPECT_TRUE(core.faultLatched());

  core.clearFault();
  EXPECT_TRUE(core.tick(2.15).moving());
}

TEST(SafetyCoreTest, LeaseExpiryReleasesToken)
{
  SafetyCore core;
  core.onOdom(3.0);
  ASSERT_TRUE(core.grantToken(ControlSource::Manual, 3.0));
  ASSERT_TRUE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.2, 0.0, 0.0}, 0.1, 3.0));

  EXPECT_TRUE(core.tick(3.09).moving());
  // 3.1 指令租约到期
  auto out = core.tick(3.15);
  EXPECT_EQ(out.reason, StopReason::LeaseExpired);
  EXPECT_EQ(core.tokenOwner(), ControlSource::None);
  // 令牌已释放，其他来源可立即申请
  EXPECT_TRUE(core.grantToken(ControlSource::Mission, 3.16));
}

TEST(SafetyCoreTest, ArbitrationBetweenSources)
{
  SafetyCore core;
  core.onOdom(1.0);
  ASSERT_TRUE(core.grantToken(ControlSource::Manual, 1.0));
  // 租约内其他来源申请失败
  EXPECT_FALSE(core.grantToken(ControlSource::Mission, 1.1));
  // 同一来源续期成功
  EXPECT_TRUE(core.grantToken(ControlSource::Manual, 1.2));
  // 过期后其他来源可以接管
  EXPECT_TRUE(core.grantToken(ControlSource::Mission, 1.55));
  EXPECT_EQ(core.tokenOwner(), ControlSource::Mission);
  // 原来源已失去令牌，不能再提交指令
  EXPECT_FALSE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.1, 0.0, 0.0}, 0.2, 1.6));
}

TEST(SafetyCoreTest, ClampsAndRejectsNonFinite)
{
  SafetyCore core;
  core.onOdom(0.0);
  ASSERT_TRUE(core.grantToken(ControlSource::Manual, 0.1));
  ASSERT_TRUE(core.submitCmd(ControlSource::Manual, VelocityCmd{5.0, -5.0, 9.0}, 0.5, 0.1));
  auto out = core.tick(0.2);
  ASSERT_TRUE(out.moving());
  EXPECT_DOUBLE_EQ(out.cmd.vx, 0.6);
  EXPECT_DOUBLE_EQ(out.cmd.vy, -0.6);
  EXPECT_DOUBLE_EQ(out.cmd.wz, 2.0);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(core.submitCmd(ControlSource::Manual, VelocityCmd{nan, 0.0, 0.0}, 0.5, 0.2));
  EXPECT_FALSE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.0, 0.0, 0.0}, nan, 0.2));
  // 被拒绝的指令不覆盖上一条有效输出
  EXPECT_TRUE(core.tick(0.22).moving());
}

TEST(SafetyCoreTest, Revoke)
{
  SafetyCore core;
  core.onOdom(1.0);
  ASSERT_TRUE(core.grantToken(ControlSource::Manual, 1.0));
  ASSERT_TRUE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.2, 0.0, 0.0}, 0.5, 1.0));
  EXPECT_TRUE(core.tick(1.05).moving());

  core.revoke(ControlSource::Manual);
  EXPECT_EQ(core.tick(1.06).reason, StopReason::NoToken);
  EXPECT_DOUBLE_EQ(core.tick(1.06).cmd.vx, 0.0);

  // 没有令牌时不能提交
  EXPECT_FALSE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.2, 0.0, 0.0}, 0.5, 1.07));
}

TEST(SafetyCoreTest, LeaseClampedToBounds)
{
  SafetyCore core;
  core.onOdom(0.0);
  ASSERT_TRUE(core.grantToken(ControlSource::Manual, 0.0));
  // lease 超上限 10s → 被夹到 1.0s：5s 时必然已过期
  ASSERT_TRUE(core.submitCmd(ControlSource::Manual, VelocityCmd{0.1, 0.0, 0.0}, 10.0, 0.0));
  EXPECT_TRUE(core.tick(0.2).moving());
  // 持续刷新 odom，排除 OdomStale 影响
  core.onOdom(1.1);
  EXPECT_EQ(core.tick(1.1).reason, StopReason::LeaseExpired);
}