#include "car_host/web_db.hpp"

#include <sqlite3.h>

#include <algorithm>
#include <filesystem>
#include <map>
#include <utility>

#include "car_host/stats.hpp"

namespace car_host
{
namespace web
{
namespace
{

struct DbHandle
{
  sqlite3 * db = nullptr;
  ~DbHandle()
  {
    if (db) {
      sqlite3_close(db);
    }
  }
};

std::string columnText(sqlite3_stmt * st, int col)
{
  const auto * txt = sqlite3_column_text(st, col);
  return txt ? reinterpret_cast<const char *>(txt) : "";
}

DbResult openReadonly(const std::string & path, int busy_timeout_ms, DbHandle & handle)
{
  DbResult r;
  std::error_code ec;
  if (!std::filesystem::exists(path, ec) || ec) {
    r.unavailable = true;
    r.message = "数据库文件不存在或不可访问: " + path;
    return r;
  }
  const int flags = SQLITE_OPEN_READONLY;
  const int rc = sqlite3_open_v2(path.c_str(), &handle.db, flags, nullptr);
  if (rc != SQLITE_OK) {
    r.unavailable = true;
    r.message = std::string("只读打开数据库失败: ") +
      (handle.db ? sqlite3_errmsg(handle.db) : sqlite3_errstr(rc));
    return r;
  }
  sqlite3_busy_timeout(handle.db, busy_timeout_ms);
  const char * pragmas =
    "PRAGMA query_only=ON;"
    "PRAGMA temp_store=MEMORY;"
    "PRAGMA cache_size=-2000;";
  char * err = nullptr;
  if (sqlite3_exec(handle.db, pragmas, nullptr, nullptr, &err) != SQLITE_OK) {
    r.unavailable = true;
    r.message = std::string("设置只读 PRAGMA 失败: ") + (err ? err : sqlite3_errmsg(handle.db));
    if (err) {
      sqlite3_free(err);
    }
    return r;
  }
  r.ok = true;
  return r;
}

DbResult prepareError(sqlite3 * db, const std::string & what)
{
  DbResult r;
  const int code = sqlite3_extended_errcode(db);
  r.unavailable = (code == SQLITE_BUSY || code == SQLITE_LOCKED ||
    code == SQLITE_CANTOPEN || code == SQLITE_IOERR || code == SQLITE_NOTADB);
  r.message = what + ": " + sqlite3_errmsg(db);
  return r;
}

int clampLast(int last)
{
  return std::max(1, std::min(100, last));
}

}  // namespace

WebDb::WebDb(std::string path, int busy_timeout_ms)
: path_(std::move(path)),
  busy_timeout_ms_(std::max(100, busy_timeout_ms))
{
}

DbResult WebDb::listRuns(int last, std::vector<RunSummary> & out) const
{
  out.clear();
  DbHandle h;
  DbResult r = openReadonly(path_, busy_timeout_ms_, h);
  if (!r.ok) {
    return r;
  }

  const char * sql =
    "SELECT id, started_at_ms, finished_at_ms, repeats, dist_m, scale, status, summary "
    "FROM runs ORDER BY started_at_ms DESC, id DESC LIMIT ?;";
  sqlite3_stmt * st = nullptr;
  if (sqlite3_prepare_v2(h.db, sql, -1, &st, nullptr) != SQLITE_OK) {
    return prepareError(h.db, "prepare runs");
  }
  sqlite3_bind_int(st, 1, clampLast(last));
  int rc = SQLITE_ROW;
  while ((rc = sqlite3_step(st)) == SQLITE_ROW) {
    RunSummary run;
    run.id = sqlite3_column_int64(st, 0);
    run.started_at_ms = sqlite3_column_int64(st, 1);
    run.finished_at_ms = sqlite3_column_int64(st, 2);
    run.repeats = sqlite3_column_int(st, 3);
    run.dist_m = sqlite3_column_double(st, 4);
    run.scale = sqlite3_column_double(st, 5);
    run.status = columnText(st, 6);
    run.summary = columnText(st, 7);
    out.push_back(std::move(run));
  }
  if (rc != SQLITE_DONE) {
    sqlite3_finalize(st);
    return prepareError(h.db, "query runs");
  }
  sqlite3_finalize(st);
  r.ok = true;
  return r;
}

DbResult WebDb::getRun(
  int64_t id, RunSummary & run, std::vector<StageDetail> & stages) const
{
  stages.clear();
  DbHandle h;
  DbResult r = openReadonly(path_, busy_timeout_ms_, h);
  if (!r.ok) {
    return r;
  }

  const char * run_sql =
    "SELECT id, started_at_ms, finished_at_ms, repeats, dist_m, scale, status, summary "
    "FROM runs WHERE id=?;";
  sqlite3_stmt * st = nullptr;
  if (sqlite3_prepare_v2(h.db, run_sql, -1, &st, nullptr) != SQLITE_OK) {
    return prepareError(h.db, "prepare run");
  }
  sqlite3_bind_int64(st, 1, id);
  const int rc = sqlite3_step(st);
  if (rc == SQLITE_DONE) {
    sqlite3_finalize(st);
    r.ok = false;
    r.not_found = true;
    r.message = "run 不存在";
    return r;
  }
  if (rc != SQLITE_ROW) {
    sqlite3_finalize(st);
    return prepareError(h.db, "query run");
  }
  run.id = sqlite3_column_int64(st, 0);
  run.started_at_ms = sqlite3_column_int64(st, 1);
  run.finished_at_ms = sqlite3_column_int64(st, 2);
  run.repeats = sqlite3_column_int(st, 3);
  run.dist_m = sqlite3_column_double(st, 4);
  run.scale = sqlite3_column_double(st, 5);
  run.status = columnText(st, 6);
  run.summary = columnText(st, 7);
  sqlite3_finalize(st);

  const char * stage_sql =
    "SELECT run_idx, stage_no, name, target_desc, actual_desc, target_value, "
    "actual_value, unit, elapsed_s, end_x, end_y, end_yaw_deg, ok, aborted "
    "FROM stages WHERE run_id=? ORDER BY run_idx, stage_no;";
  sqlite3_stmt * ss = nullptr;
  if (sqlite3_prepare_v2(h.db, stage_sql, -1, &ss, nullptr) != SQLITE_OK) {
    return prepareError(h.db, "prepare stages");
  }
  sqlite3_bind_int64(ss, 1, id);
  int src = SQLITE_ROW;
  while ((src = sqlite3_step(ss)) == SQLITE_ROW) {
    StageDetail s;
    s.run_idx = sqlite3_column_int(ss, 0);
    s.stage_no = sqlite3_column_int(ss, 1);
    s.name = columnText(ss, 2);
    s.target_desc = columnText(ss, 3);
    s.actual_desc = columnText(ss, 4);
    s.target_value = sqlite3_column_double(ss, 5);
    s.actual_value = sqlite3_column_double(ss, 6);
    s.unit = columnText(ss, 7);
    s.elapsed_s = sqlite3_column_double(ss, 8);
    s.end_x = sqlite3_column_double(ss, 9);
    s.end_y = sqlite3_column_double(ss, 10);
    s.end_yaw_deg = sqlite3_column_double(ss, 11);
    s.ok = sqlite3_column_int(ss, 12) != 0;
    s.aborted = sqlite3_column_int(ss, 13) != 0;
    stages.push_back(std::move(s));
  }
  if (src != SQLITE_DONE) {
    sqlite3_finalize(ss);
    return prepareError(h.db, "query stages");
  }
  sqlite3_finalize(ss);
  r.ok = true;
  return r;
}

DbResult WebDb::stageStats(int last, StatsResult & out) const
{
  out = StatsResult{};
  DbHandle h;
  DbResult r = openReadonly(path_, busy_timeout_ms_, h);
  if (!r.ok) {
    return r;
  }

  struct Agg
  {
    std::string name;
    std::string unit = "m";
    double target = 0.0;
    std::vector<StageStatSample> samples;
  };
  std::map<int, Agg> aggs;

  const char * sql =
    "SELECT r.id, r.status, s.stage_no, s.name, s.target_value, s.actual_value, "
    "s.unit, s.elapsed_s "
    "FROM (SELECT id, status FROM runs ORDER BY started_at_ms DESC, id DESC LIMIT ?) r "
    "LEFT JOIN stages s ON s.run_id = r.id "
    "ORDER BY r.id DESC, s.stage_no, s.run_idx;";
  sqlite3_stmt * st = nullptr;
  if (sqlite3_prepare_v2(h.db, sql, -1, &st, nullptr) != SQLITE_OK) {
    return prepareError(h.db, "prepare stats");
  }
  sqlite3_bind_int(st, 1, clampLast(last));

  int64_t last_run_id = -1;
  int rc = SQLITE_ROW;
  while ((rc = sqlite3_step(st)) == SQLITE_ROW) {
    const int64_t run_id = sqlite3_column_int64(st, 0);
    const std::string status = columnText(st, 1);
    if (run_id != last_run_id) {
      last_run_id = run_id;
      out.total_runs++;
      if (status == "succeeded") {
        out.succeeded_runs++;
      }
    }
    if (status != "succeeded" || sqlite3_column_type(st, 2) == SQLITE_NULL) {
      continue;
    }
    const int stage_no = sqlite3_column_int(st, 2);
    auto & agg = aggs[stage_no];
    if (agg.name.empty()) {
      agg.name = columnText(st, 3);
      agg.target = sqlite3_column_double(st, 4);
      agg.unit = columnText(st, 6);
      if (agg.unit.empty()) {
        agg.unit = "m";
      }
    }
    agg.samples.push_back(
      StageStatSample{sqlite3_column_double(st, 5), sqlite3_column_double(st, 7)});
  }
  if (rc != SQLITE_DONE) {
    sqlite3_finalize(st);
    return prepareError(h.db, "query stats");
  }
  sqlite3_finalize(st);

  for (const auto & kv : aggs) {
    const StageStats st = computeStageStats(kv.second.samples, kv.second.target);
    StageStatRow row;
    row.stage_no = kv.first;
    row.name = kv.second.name;
    row.unit = kv.second.unit;
    row.count = st.count;
    row.target = st.target;
    row.mean_actual = st.mean_actual;
    row.stddev = st.stddev;
    row.max_abs_error = st.max_abs_error;
    row.mean_elapsed = st.mean_elapsed;
    out.stages.push_back(std::move(row));
  }
  r.ok = true;
  return r;
}

DbResult WebDb::listIncidents(int last, std::vector<IncidentRow> & out) const
{
  out.clear();
  DbHandle h;
  DbResult r = openReadonly(path_, busy_timeout_ms_, h);
  if (!r.ok) {
    return r;
  }

  const char * sql =
    "SELECT id, ts_ms, run_id, kind, detail, sample_count "
    "FROM incidents ORDER BY ts_ms DESC, id DESC LIMIT ?;";
  sqlite3_stmt * st = nullptr;
  if (sqlite3_prepare_v2(h.db, sql, -1, &st, nullptr) != SQLITE_OK) {
    return prepareError(h.db, "prepare incidents");
  }
  sqlite3_bind_int(st, 1, clampLast(last));
  int rc = SQLITE_ROW;
  while ((rc = sqlite3_step(st)) == SQLITE_ROW) {
    IncidentRow row;
    row.id = sqlite3_column_int64(st, 0);
    row.ts_ms = sqlite3_column_int64(st, 1);
    row.has_run_id = sqlite3_column_type(st, 2) != SQLITE_NULL;
    row.run_id = row.has_run_id ? sqlite3_column_int64(st, 2) : -1;
    row.kind = columnText(st, 3);
    row.detail = columnText(st, 4);
    row.sample_count = sqlite3_column_int(st, 5);
    out.push_back(std::move(row));
  }
  if (rc != SQLITE_DONE) {
    sqlite3_finalize(st);
    return prepareError(h.db, "query incidents");
  }
  sqlite3_finalize(st);
  r.ok = true;
  return r;
}

}  // namespace web
}  // namespace car_host