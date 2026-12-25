#ifndef CAR_HOST__STATS_HPP_
#define CAR_HOST__STATS_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace car_host
{

struct StageStatSample
{
  double actual_value = 0.0;
  double elapsed_s = 0.0;
};

struct StageStats
{
  int count = 0;
  double target = 0.0;
  double mean_actual = 0.0;
  double stddev = 0.0;      // 样本标准差（n-1）；n<=1 时为 0
  double max_abs_error = 0.0;
  double mean_elapsed = 0.0;
};

// 同一阶段的多次验收统计；actual/target 单位一致（m 或 rad）。
inline StageStats computeStageStats(
  const std::vector<StageStatSample> & samples, double target)
{
  StageStats st;
  st.count = static_cast<int>(samples.size());
  st.target = target;
  if (samples.empty()) {
    return st;
  }

  double sum_actual = 0.0;
  double sum_elapsed = 0.0;
  double max_abs = 0.0;
  for (const auto & s : samples) {
    sum_actual += s.actual_value;
    sum_elapsed += s.elapsed_s;
    max_abs = std::max(max_abs, std::fabs(s.actual_value - target));
  }
  st.mean_actual = sum_actual / static_cast<double>(samples.size());
  st.max_abs_error = max_abs;
  st.mean_elapsed = sum_elapsed / static_cast<double>(samples.size());

  if (samples.size() > 1) {
    double sq = 0.0;
    for (const auto & s : samples) {
      const double d = s.actual_value - st.mean_actual;
      sq += d * d;
    }
    st.stddev = std::sqrt(sq / static_cast<double>(samples.size() - 1));
  }
  return st;
}

}  // namespace car_host

#endif  // CAR_HOST__STATS_HPP_