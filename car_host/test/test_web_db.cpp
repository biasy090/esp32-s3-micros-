#include <gtest/gtest.h>

#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "car_host/recorder_db.hpp"
#include "car_host/web_db.hpp"

using car_host::IncidentInput;
using car_host::RecorderDb;
using car_host::RunRecordInput;
using car_host::StageRow;
using car_host::web::WebDb;

namespace
{

std::string tempDbPath()
{
  return "/tmp/car_web_db_test_" + std::to_string(::getpid()) + ".db";
}

void removeDbFiles(const std::string & path)
{
  std::error_code ec;
  std::filesystem::remove(path, ec);
  std::filesystem::remove(path + "-wal", ec);
  std::filesystem::remove(path + "-shm", ec);
}

StageRow makeStage(int no, const std::string & name, double actual, double elapsed)
{
  StageRow s;
  s.run_idx = 1;
  s.stage_no = no;
  s.name = name;
  s.target_desc = "target";
  s.actual_desc = "actual";
  s.target_value = 0.5;
  s.actual_value = actual;
  s.unit = "m";
  s.elapsed_s = elapsed;
  s.end_x = 0.1;
  s.end_y = 0.2;
  s.end_yaw_deg = 1.0;
  s.ok = true;
  s.aborted = false;
  return s;
}

RunRecordInput makeRun(
  const std::string & status, int64_t started, int64_t finished,
  std::vector<StageRow> stages)
{
  RunRecordInput r;
  r.repeats = 1;
  r.dist_m = 0.5;
  r.scale = 1.0;
  r.status = status;
  r.summary = "summary-" + status;
  r.started_at_ms = started;
  r.finished_at_ms = finished;
  r.stages = std::move(stages);
  return r;
}

}  // namespace

TEST(WebDbTest, ListRunsAndGetRun)
{
  const std::string path = tempDbPath();
  removeDbFiles(path);

  RecorderDb db;
  std::string err;
  ASSERT_TRUE(db.open(path, 8000, 5000, err)) << err;

  ASSERT_TRUE(db.beginImmediate(err)) << err;
  int64_t id1 = 0;
  int64_t id2 = 0;
  int64_t id3 = 0;
  ASSERT_TRUE(db.insertRun(
    makeRun("succeeded", 1000, 2000,
    {makeStage(1, "S1", 0.51, 3.0), makeStage(2, "S2", 0.52, 3.2)}), &id1, err)) << err;
  ASSERT_TRUE(db.insertRun(
    makeRun("succeeded", 3000, 4000, {makeStage(1, "S1", 0.55, 3.4)}), &id2, err)) << err;
  ASSERT_TRUE(db.insertRun(
    makeRun("aborted", 5000, 6000, {makeStage(1, "S1", 0.20, 1.0)}), &id3, err)) << err;
  ASSERT_TRUE(db.commit(err)) << err;
  EXPECT_EQ(id1, 1);
  EXPECT_EQ(id2, 2);
  EXPECT_EQ(id3, 3);

  WebDb web(path);
  std::vector<car_host::web::RunSummary> runs;
  auto r = web.listRuns(2, runs);
  ASSERT_TRUE(r.ok) << r.message;
  ASSERT_EQ(runs.size(), 2u);
  EXPECT_EQ(runs[0].id, 3);
  EXPECT_EQ(runs[0].status, "aborted");
  EXPECT_EQ(runs[1].id, 2);
  EXPECT_EQ(runs[1].status, "succeeded");
  EXPECT_EQ(runs[1].repeats, 1);
  EXPECT_DOUBLE_EQ(runs[1].dist_m, 0.5);

  car_host::web::RunSummary run;
  std::vector<car_host::web::StageDetail> stages;
  r = web.getRun(1, run, stages);
  ASSERT_TRUE(r.ok) << r.message;
  EXPECT_EQ(run.id, 1);
  EXPECT_EQ(run.status, "succeeded");
  ASSERT_EQ(stages.size(), 2u);
  EXPECT_EQ(stages[0].stage_no, 1);
  EXPECT_EQ(stages[0].name, "S1");
  EXPECT_DOUBLE_EQ(stages[0].actual_value, 0.51);
  EXPECT_TRUE(stages[0].ok);
  EXPECT_FALSE(stages[0].aborted);
  EXPECT_EQ(stages[1].stage_no, 2);

  r = web.getRun(999, run, stages);
  EXPECT_FALSE(r.ok);
  EXPECT_TRUE(r.not_found);
  EXPECT_FALSE(r.unavailable);
  EXPECT_TRUE(stages.empty());

  db.close();
  removeDbFiles(path);
}

TEST(WebDbTest, StatsOnlyCountSucceededRuns)
{
  const std::string path = tempDbPath();
  removeDbFiles(path);

  RecorderDb db;
  std::string err;
  ASSERT_TRUE(db.open(path, 8000, 5000, err)) << err;
  ASSERT_TRUE(db.beginImmediate(err)) << err;
  ASSERT_TRUE(db.insertRun(
    makeRun("succeeded", 1000, 2000,
    {makeStage(1, "S1", 0.51, 3.0), makeStage(2, "S2", 0.52, 3.2)}), nullptr, err)) << err;
  ASSERT_TRUE(db.insertRun(
    makeRun("succeeded", 3000, 4000, {makeStage(1, "S1", 0.55, 3.4)}), nullptr, err)) << err;
  ASSERT_TRUE(db.insertRun(
    makeRun("aborted", 5000, 6000, {makeStage(1, "S1", 0.20, 1.0)}), nullptr, err)) << err;
  ASSERT_TRUE(db.commit(err)) << err;

  WebDb web(path);
  car_host::web::StatsResult stats;
  const auto r = web.stageStats(3, stats);
  ASSERT_TRUE(r.ok) << r.message;
  EXPECT_EQ(stats.total_runs, 3);
  EXPECT_EQ(stats.succeeded_runs, 2);
  ASSERT_FALSE(stats.stages.empty());
  const auto & s1 = stats.stages[0];
  EXPECT_EQ(s1.stage_no, 1);
  EXPECT_EQ(s1.name, "S1");
  EXPECT_EQ(s1.unit, "m");
  EXPECT_EQ(s1.count, 2);
  EXPECT_DOUBLE_EQ(s1.target, 0.5);
  EXPECT_NEAR(s1.mean_actual, 0.53, 1e-9);
  EXPECT_NEAR(s1.stddev, std::sqrt(0.0008), 1e-9);
  EXPECT_NEAR(s1.max_abs_error, 0.05, 1e-9);
  EXPECT_NEAR(s1.mean_elapsed, 3.2, 1e-9);

  // last=1 只统计最近一轮（aborted）：没有成功样本
  car_host::web::StatsResult recent;
  ASSERT_TRUE(web.stageStats(1, recent).ok);
  EXPECT_EQ(recent.total_runs, 1);
  EXPECT_EQ(recent.succeeded_runs, 0);
  EXPECT_TRUE(recent.stages.empty());

  db.close();
  removeDbFiles(path);
}

TEST(WebDbTest, IncidentsAndMissingDatabase)
{
  const std::string path = tempDbPath();
  removeDbFiles(path);

  RecorderDb db;
  std::string err;
  ASSERT_TRUE(db.open(path, 8000, 5000, err)) << err;
  ASSERT_TRUE(db.beginImmediate(err)) << err;
  int64_t run_id = 0;
  ASSERT_TRUE(db.insertRun(
    makeRun("succeeded", 500, 800, {makeStage(1, "S1", 0.51, 3.0)}), &run_id, err)) << err;
  IncidentInput inc;
  inc.ts_ms = 1000;
  inc.kind = "fault";
  inc.detail = "fault detail";
  ASSERT_TRUE(db.insertIncident(inc, nullptr, err)) << err;
  inc.ts_ms = 2000;
  inc.kind = "odom_stale";
  inc.detail = "stale";
  inc.run_id = run_id;
  inc.has_run_id = true;
  ASSERT_TRUE(db.insertIncident(inc, nullptr, err)) << err;
  ASSERT_TRUE(db.commit(err)) << err;

  WebDb web(path);
  std::vector<car_host::web::IncidentRow> rows;
  const auto r = web.listIncidents(10, rows);
  ASSERT_TRUE(r.ok) << r.message;
  ASSERT_EQ(rows.size(), 2u);
  EXPECT_EQ(rows[0].kind, "odom_stale");
  EXPECT_TRUE(rows[0].has_run_id);
  EXPECT_EQ(rows[0].run_id, 1);
  EXPECT_EQ(rows[1].kind, "fault");
  EXPECT_FALSE(rows[1].has_run_id);
  EXPECT_EQ(rows[1].run_id, -1);

  db.close();
  removeDbFiles(path);

  WebDb missing(path);
  std::vector<car_host::web::RunSummary> runs;
  const auto miss = missing.listRuns(5, runs);
  EXPECT_FALSE(miss.ok);
  EXPECT_TRUE(miss.unavailable);
  EXPECT_FALSE(miss.not_found);
  EXPECT_FALSE(miss.message.empty());
}