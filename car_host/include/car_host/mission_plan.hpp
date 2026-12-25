#ifndef CAR_HOST__MISSION_PLAN_HPP_
#define CAR_HOST__MISSION_PLAN_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "car_host/mission_math.hpp"

namespace car_host
{

constexpr int kMaxRepeats = 20;
constexpr double kDefaultDistM = 0.50;
constexpr double kDefaultScale = 1.0;

struct GoalParams
{
  int repeats = 1;
  double dist_m = kDefaultDistM;
  double scale = kDefaultScale;
};

// 零值/负值/非有限值一律回默认；repeats 上限 20（防止误发一长串任务）
inline GoalParams normalizeGoal(int32_t repeats, double dist_m, double scale)
{
  GoalParams gp;
  gp.repeats = (repeats <= 0) ? 1 : std::min<int>(repeats, kMaxRepeats);
  gp.dist_m = (std::isfinite(dist_m) && dist_m > 0.0) ? dist_m : kDefaultDistM;
  gp.scale = (std::isfinite(scale) && scale > 0.0) ? scale : kDefaultScale;
  return gp;
}

struct StageSpec
{
  int stage_no = 0;
  std::string name;
  std::string target_desc;
  StageKind kind = StageKind::Forward;
  double target = 0.0;     // 正的目标量：S1~S4 为米，S5/S6 为弧度
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  double timeout_s = 0.0;
};

// 六段验收序列：前移 → 左移 → 右移 → 后退回原点 → 原地左转 360° → 原地右转 360°。
// 平移阶段首尾相接回到起点，左右自转互相抵消，方便每一轮结束后复位并确认下一轮。
inline std::vector<StageSpec> makeStages(const GoalParams & gp)
{
  const double dist = gp.dist_m;
  const double v = 0.20 * gp.scale;        // S1~S4 平移速度
  const double w = 0.80 * gp.scale;        // S5/S6 原地转速

  const double dist_timeout = std::max(4.0, dist / v * 2.5 + 3.0);
  const double turn360_s = 2.0 * kPi;
  const double turn360_timeout = std::max(6.0, turn360_s / w * 1.8 + 3.0);

  auto fmt = [](const char * prefix, double value, const char * unit) {
      char buf[64];
      std::snprintf(buf, sizeof(buf), "%s %.2f %s", prefix, value, unit);
      return std::string(buf);
    };

  std::vector<StageSpec> stages;
  stages.reserve(6);

  StageSpec s1;
  s1.stage_no = 1;
  s1.name = "S1 前移";
  s1.target_desc = fmt("前进", dist, "m");
  s1.kind = StageKind::Forward;
  s1.target = dist;
  s1.vx = +v;
  s1.timeout_s = dist_timeout;
  stages.push_back(s1);

  StageSpec s2;
  s2.stage_no = 2;
  s2.name = "S2 左横移";
  s2.target_desc = fmt("左移", dist, "m");
  s2.kind = StageKind::Lateral;
  s2.target = dist;
  s2.vy = +v;
  s2.timeout_s = dist_timeout;
  stages.push_back(s2);

  StageSpec s3;
  s3.stage_no = 3;
  s3.name = "S3 右横移";
  s3.target_desc = fmt("右移", dist, "m");
  s3.kind = StageKind::LateralRight;
  s3.target = dist;
  s3.vy = -v;
  s3.timeout_s = dist_timeout;
  stages.push_back(s3);

  StageSpec s4;
  s4.stage_no = 4;
  s4.name = "S4 后退";
  s4.target_desc = fmt("后退", dist, "m");
  s4.kind = StageKind::Backward;
  s4.target = dist;
  s4.vx = -v;
  s4.timeout_s = dist_timeout;
  stages.push_back(s4);

  StageSpec s5;
  s5.stage_no = 5;
  s5.name = "S5 原地左转";
  s5.target_desc = "左转 360°";
  s5.kind = StageKind::Turn;
  s5.target = turn360_s;
  s5.wz = +w;
  s5.timeout_s = turn360_timeout;
  stages.push_back(s5);

  StageSpec s6;
  s6.stage_no = 6;
  s6.name = "S6 原地右转";
  s6.target_desc = "右转 360°";
  s6.kind = StageKind::TurnRight;
  s6.target = turn360_s;
  s6.wz = -w;
  s6.timeout_s = turn360_timeout;
  stages.push_back(s6);

  return stages;
}

// 朝目标方向的累计量（用于 feedback.progress 与判定）
inline double measuredTowardTarget(StageKind kind, const StageProgress & p)
{
  switch (kind) {
    case StageKind::Forward: return p.fwd;
    case StageKind::Backward: return -p.fwd;
    case StageKind::Lateral: return p.lat;
    case StageKind::LateralRight: return -p.lat;
    case StageKind::Turn: return p.dyaw;
    case StageKind::TurnRight: return -p.dyaw;
  }
  return 0.0;
}

struct StageResult
{
  int run_idx = 0;
  int stage_no = 0;
  std::string name;
  std::string target_desc;
  std::string actual_desc;
  double target_value = 0.0;   // 目标量：S1~S4 为米，S5/S6 为弧度
  double actual_value = 0.0;   // 朝目标方向的实测累计量，单位同 target_value
  std::string unit;            // "m" 或 "rad"
  double elapsed_s = 0.0;
  Pose2D end_pose;
  bool ok = true;
  bool aborted = false;
};

inline std::string formatActual(StageKind kind, const StageProgress & p)
{
  char buf[96];
  switch (kind) {
    case StageKind::Forward:
      std::snprintf(buf, sizeof(buf), "前进 %.3f m", p.fwd);
      break;
    case StageKind::Backward:
      std::snprintf(buf, sizeof(buf), "后退 %.3f m", -p.fwd);
      break;
    case StageKind::Lateral:
      std::snprintf(buf, sizeof(buf), "左移 %.3f m", p.lat);
      break;
    case StageKind::LateralRight:
      std::snprintf(buf, sizeof(buf), "右移 %.3f m", -p.lat);
      break;
    case StageKind::Turn:
      std::snprintf(buf, sizeof(buf), "左转 %.1f°", p.dyaw * 180.0 / kPi);
      break;
    case StageKind::TurnRight:
      std::snprintf(buf, sizeof(buf), "右转 %.1f°", -p.dyaw * 180.0 / kPi);
      break;
  }
  return std::string(buf);
}

inline std::string formatSummaryHeader(int run_idx, int repeats)
{
  char buf[160];
  std::snprintf(
    buf, sizeof(buf),
    "===== 第 %d/%d 轮 =====\n"
    "阶段          目标          实测(odom)       用时    结束位姿(x, y, yaw)\n",
    run_idx, repeats);
  return std::string(buf);
}

inline std::string formatStageRow(const StageResult & r)
{
  char buf[256];
  std::snprintf(
    buf, sizeof(buf),
    "%-10s    %-12s  %-14s  %5.2fs  (%+.3f, %+.3f, %+.2f°)\n",
    r.name.c_str(), r.target_desc.c_str(), r.actual_desc.c_str(),
    r.elapsed_s, r.end_pose.x, r.end_pose.y, r.end_pose.yaw * 180.0 / kPi);
  return std::string(buf);
}

inline std::string formatFinalPose(const Pose2D & pose)
{
  char buf[128];
  std::snprintf(
    buf, sizeof(buf), "最终位姿: x=%+.3f m  y=%+.3f m  yaw=%+.2f°\n",
    pose.x, pose.y, pose.yaw * 180.0 / kPi);
  return std::string(buf);
}

}  // namespace car_host

#endif  // CAR_HOST__MISSION_PLAN_HPP_