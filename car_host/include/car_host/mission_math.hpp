#ifndef CAR_HOST__MISSION_MATH_HPP_
#define CAR_HOST__MISSION_MATH_HPP_

#include <cmath>

namespace car_host
{

constexpr double kPi = 3.14159265358979323846;

inline double wrapPi(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct StageProgress
{
  double fwd = 0.0;   // 沿车头方向累计位移 (m)
  double lat = 0.0;   // 向左方向累计位移 (m)
  double dyaw = 0.0;  // 累计转角 (rad，连续值)
};

enum class StageKind
{
  Forward,
  Backward,
  Lateral,       // 左横移（lat 正向）
  LateralRight,  // 右横移（lat 负向）
  Turn,          // 左转（dyaw 正向）
  TurnRight      // 右转（dyaw 负向）
};

// 把一帧 odom 增量投影到当前车体系并累加（与 motion_test.py 同算法）
inline void integratePoseStep(StageProgress & acc, Pose2D & last, const Pose2D & now)
{
  const double dx = now.x - last.x;
  const double dy = now.y - last.y;
  const double c = std::cos(now.yaw);
  const double s = std::sin(now.yaw);
  acc.fwd += dx * c + dy * s;
  acc.lat += -dx * s + dy * c;
  acc.dyaw += wrapPi(now.yaw - last.yaw);
  last = now;
}

// 阶段终止判定。转向阶段支持提前量：
//   左转：dyaw + max(0, wz)*lead >= target
//   右转：-dyaw + max(0, -wz)*lead >= target
inline bool stageReached(
  StageKind kind, const StageProgress & progress, double target,
  double wz_measured, double turn_lead_s)
{
  switch (kind) {
    case StageKind::Forward:
      return progress.fwd >= target;
    case StageKind::Backward:
      return progress.fwd <= -target;
    case StageKind::Lateral:
      return progress.lat >= target;
    case StageKind::LateralRight:
      return progress.lat <= -target;
    case StageKind::Turn: {
        const double lead = (wz_measured > 0.0 ? wz_measured : 0.0) * turn_lead_s;
        return progress.dyaw + lead >= target;
      }
    case StageKind::TurnRight: {
        const double lead = (wz_measured < 0.0 ? -wz_measured : 0.0) * turn_lead_s;
        return -progress.dyaw + lead >= target;
      }
  }
  return false;
}

}  // namespace car_host

#endif  // CAR_HOST__MISSION_MATH_HPP_