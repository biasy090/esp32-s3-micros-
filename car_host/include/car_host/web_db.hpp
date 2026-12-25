#ifndef CAR_HOST__WEB_DB_HPP_
#define CAR_HOST__WEB_DB_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace car_host
{
namespace web
{

struct DbResult
{
  bool ok = false;
  bool not_found = false;
  bool unavailable = false;
  std::string message;
};

struct RunSummary
{
  int64_t id = 0;
  int64_t started_at_ms = 0;
  int64_t finished_at_ms = 0;
  int repeats = 0;
  double dist_m = 0.0;
  double scale = 0.0;
  std::string status;
  std::string summary;
};

struct StageDetail
{
  int run_idx = 0;
  int stage_no = 0;
  std::string name;
  std::string target_desc;
  std::string actual_desc;
  double target_value = 0.0;
  double actual_value = 0.0;
  std::string unit;
  double elapsed_s = 0.0;
  double end_x = 0.0;
  double end_y = 0.0;
  double end_yaw_deg = 0.0;
  bool ok = false;
  bool aborted = false;
};

struct IncidentRow
{
  int64_t id = 0;
  int64_t ts_ms = 0;
  int64_t run_id = -1;
  bool has_run_id = false;
  std::string kind;
  std::string detail;
  int sample_count = 0;
};

struct StageStatRow
{
  int stage_no = 0;
  std::string name;
  std::string unit;
  int count = 0;
  double target = 0.0;
  double mean_actual = 0.0;
  double stddev = 0.0;
  double max_abs_error = 0.0;
  double mean_elapsed = 0.0;
};

struct StatsResult
{
  int total_runs = 0;
  int succeeded_runs = 0;
  std::vector<StageStatRow> stages;
};

// car_web 的只读 SQLite 查询层。
// 每次查询使用独立的 SQLITE_OPEN_READONLY 连接 + query_only=ON + busy_timeout，
// 查完立即关闭，不长期持有读事务；所有 SQL 参数绑定，不拼接用户输入。
class WebDb
{
public:
  explicit WebDb(std::string path, int busy_timeout_ms = 2000);

  DbResult listRuns(int last, std::vector<RunSummary> & out) const;
  DbResult getRun(
    int64_t id, RunSummary & run, std::vector<StageDetail> & stages) const;
  DbResult stageStats(int last, StatsResult & out) const;
  DbResult listIncidents(int last, std::vector<IncidentRow> & out) const;

  const std::string & path() const {return path_;}

private:
  std::string path_;
  int busy_timeout_ms_ = 2000;
};

}  // namespace web
}  // namespace car_host

#endif  // CAR_HOST__WEB_DB_HPP_