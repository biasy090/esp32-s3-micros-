#include <gtest/gtest.h>

#include <sqlite3.h>
#include <unistd.h>

#include <filesystem>
#include <string>
#include <vector>

#include "car_host/recorder_db.hpp"

using car_host::EventRowInput;
using car_host::IncidentInput;
using car_host::RecorderDb;
using car_host::RunRecordInput;
using car_host::StageRow;
using car_host::TelemetrySample;

namespace
{

std::string tempDbPath()
{
  return "/tmp/car_recorder_test_" + std::to_string(::getpid()) + ".db";
}

void removeDbFiles(const std::string & path)
{
  std::error_code ec;
  std::filesystem::remove(path, ec);
  std::filesystem::remove(path + "-wal", ec);
  std::filesystem::remove(path + "-shm", ec);
}

}  // namespace

TEST(RecorderDbTest, FilesystemGuard)
{
  EXPECT_FALSE(car_host::isAllowedFsType(0x6969));       // NFS
  EXPECT_FALSE(car_host::isAllowedFsType(0x517B));       // SMB
  EXPECT_FALSE(car_host::isAllowedFsType(0xFF534D42));   // CIFS
  EXPECT_FALSE(car_host::isAllowedFsType(0x65735546));   // FUSE
  EXPECT_TRUE(car_host::isAllowedFsType(0xEF53));        // ext4
  EXPECT_TRUE(car_host::isAllowedFsType(0x01021994));    // tmpfs
}

TEST(RecorderDbTest, OpenPragmasSchemaAndIndexes)
{
  const std::string path = tempDbPath();
  removeDbFiles(path);

  RecorderDb db;
  std::string err;
  ASSERT_TRUE(db.open(path, 8000, 5000, err)) << err;

  EXPECT_EQ(db.queryPragmaText("journal_mode"), "wal");
  EXPECT_EQ(db.queryPragmaInt("synchronous"), 1);
  EXPECT_EQ(db.queryPragmaInt("wal_autocheckpoint"), 0);
  EXPECT_EQ(db.queryPragmaInt("foreign_keys"), 1);
  EXPECT_EQ(db.queryPragmaInt("temp_store"), 2);
  EXPECT_EQ(db.queryPragmaInt("cache_size"), -8000);
  EXPECT_EQ(db.integrityCheck(), "ok");

  int64_t n = 0;
  ASSERT_TRUE(db.queryInt(
    "SELECT COUNT(*) FROM sqlite_master WHERE type='index' AND "
    "name='idx_runs_started_at';", n, err)) << err;
  EXPECT_EQ(n, 1);
  ASSERT_TRUE(db.queryInt(
    "SELECT COUNT(*) FROM sqlite_master WHERE type='index' AND "
    "name='idx_events_ts';", n, err)) << err;
  EXPECT_EQ(n, 1);

  db.close();
  removeDbFiles(path);
}

TEST(RecorderDbTest, InsertRunStagesEventIncidentAndRollback)
{
  const std::string path = tempDbPath();
  removeDbFiles(path);

  RecorderDb db;
  std::string err;
  ASSERT_TRUE(db.open(path, 8000, 5000, err)) << err;

  RunRecordInput run;
  run.repeats = 1;
  run.dist_m = 0.5;
  run.scale = 1.0;
  run.status = "succeeded";
  run.summary = "summary text";
  run.started_at_ms = 1000;
  run.finished_at_ms = 2000;
  for (int i = 1; i <= 2; ++i) {
    StageRow s;
    s.run_idx = 1;
    s.stage_no = i;
    s.name = "S" + std::to_string(i);
    s.target_desc = "target";
    s.actual_desc = "actual";
    s.target_value = 0.5;
    s.actual_value = 0.51;
    s.unit = "m";
    s.elapsed_s = 3.3;
    s.end_x = 0.5;
    s.end_y = 0.0;
    s.end_yaw_deg = 0.0;
    s.ok = true;
    s.aborted = false;
    run.stages.push_back(s);
  }

  ASSERT_TRUE(db.beginImmediate(err)) << err;
  int64_t run_id = -1;
  ASSERT_TRUE(db.insertRun(run, &run_id, err)) << err;
  EXPECT_EQ(run_id, 1);

  EventRowInput ev;
  ev.ts_ms = 1500;
  ev.run_id = run_id;
  ev.has_run_id = true;
  ev.level = "INFO";
  ev.kind = "mission_started";
  ev.detail = "test";
  ASSERT_TRUE(db.insertEvent(ev, err)) << err;

  IncidentInput inc;
  inc.ts_ms = 1600;
  inc.kind = "fault";
  inc.detail = "test fault";
  TelemetrySample s;
  s.t_ms = 1550;
  s.x = 0.1;
  s.status = 2;
  inc.samples.push_back(s);
  s.t_ms = 1650;
  s.x = 0.2;
  inc.samples.push_back(s);
  int64_t incident_id = -1;
  ASSERT_TRUE(db.insertIncident(inc, &incident_id, err)) << err;
  EXPECT_EQ(incident_id, 1);
  ASSERT_TRUE(db.commit(err)) << err;

  int64_t n = 0;
  ASSERT_TRUE(db.queryInt("SELECT COUNT(*) FROM runs;", n, err)) << err;
  EXPECT_EQ(n, 1);
  ASSERT_TRUE(db.queryInt("SELECT COUNT(*) FROM stages;", n, err)) << err;
  EXPECT_EQ(n, 2);
  ASSERT_TRUE(db.queryInt("SELECT COUNT(*) FROM events;", n, err)) << err;
  EXPECT_EQ(n, 1);
  ASSERT_TRUE(db.queryInt("SELECT COUNT(*) FROM incidents;", n, err)) << err;
  EXPECT_EQ(n, 1);
  ASSERT_TRUE(db.queryInt("SELECT COUNT(*) FROM samples;", n, err)) << err;
  EXPECT_EQ(n, 2);
  ASSERT_TRUE(db.queryInt(
    "SELECT COUNT(*) FROM samples WHERE incident_id=1 AND t_ms=1550;", n, err))
  << err;
  EXPECT_EQ(n, 1);

  // 回滚：insertRun 后不 commit，runs 仍然只有 1 条
  ASSERT_TRUE(db.beginImmediate(err)) << err;
  ASSERT_TRUE(db.insertRun(run, nullptr, err)) << err;
  db.rollback();
  ASSERT_TRUE(db.queryInt("SELECT COUNT(*) FROM runs;", n, err)) << err;
  EXPECT_EQ(n, 1);

  // 外键约束：插入不存在的 run_id 的 stage 失败（先直接验证事件外键）
  ASSERT_TRUE(db.beginImmediate(err)) << err;
  EventRowInput bad;
  bad.ts_ms = 3000;
  bad.run_id = 999;
  bad.has_run_id = true;
  bad.level = "INFO";
  bad.kind = "bad";
  bad.detail = "fk";
  EXPECT_FALSE(db.insertEvent(bad, err));
  db.rollback();

  EXPECT_EQ(db.integrityCheck(), "ok");
  int lf = -1;
  int cf = -1;
  ASSERT_TRUE(db.checkpoint(SQLITE_CHECKPOINT_TRUNCATE, &lf, &cf, err)) << err;
  EXPECT_EQ(db.walSizeBytes(), 0u);

  db.close();
  removeDbFiles(path);
}