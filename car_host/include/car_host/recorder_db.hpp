#ifndef CAR_HOST__RECORDER_DB_HPP_
#define CAR_HOST__RECORDER_DB_HPP_

#include <sqlite3.h>
#include <sys/vfs.h>

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "car_host/snapshot_ring.hpp"

namespace car_host
{

// 这些文件系统可能导致 SQLite 损坏或锁语义异常：NFS / SMB / CIFS / FUSE。
// 仅用于判断，不尝试修复。
inline bool isAllowedFsType(long f_type)
{
  constexpr long kNfs = 0x6969;
  constexpr long kSmb = 0x517B;
  constexpr long kCifs = 0xFF534D42;
  constexpr long kFuse = 0x65735546;
  return f_type != kNfs && f_type != kSmb && f_type != kCifs && f_type != kFuse;
}

inline int64_t wallNowMs()
{
  using clock = std::chrono::system_clock;
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    clock::now().time_since_epoch()).count();
}

struct StageRow
{
  int run_idx = 0;
  int stage_no = 0;
  bool ok = true;
  bool aborted = false;
  double end_x = 0.0;
  double end_y = 0.0;
  double end_yaw_deg = 0.0;
  double elapsed_s = 0.0;
  double target_value = 0.0;
  double actual_value = 0.0;
  std::string unit;
  std::string name;
  std::string target_desc;
  std::string actual_desc;
};

struct RunRecordInput
{
  int32_t repeats = 0;
  double dist_m = 0.0;
  double scale = 0.0;
  std::string status;
  std::string summary;
  int64_t started_at_ms = 0;
  int64_t finished_at_ms = 0;
  std::vector<StageRow> stages;
};

struct EventRowInput
{
  int64_t ts_ms = 0;
  int64_t run_id = -1;   // <0 表示 NULL
  bool has_run_id = false;
  std::string level = "INFO";
  std::string kind;
  std::string detail;
};

struct IncidentInput
{
  int64_t ts_ms = 0;
  int64_t run_id = -1;
  bool has_run_id = false;
  std::string kind;
  std::string detail;
  std::vector<TelemetrySample> samples;
};

class RecorderDb
{
public:
  RecorderDb() = default;
  ~RecorderDb() {close();}

  RecorderDb(const RecorderDb &) = delete;
  RecorderDb & operator=(const RecorderDb &) = delete;

  bool open(
    const std::string & path, int cache_size_kb, int busy_timeout_ms,
    std::string & err)
  {
    close();
    path_ = path;

    std::filesystem::path p(path);
    std::filesystem::path parent = p.parent_path();
    if (parent.empty()) {
      parent = ".";
    }
    std::error_code ec;
    std::filesystem::create_directories(parent, ec);
    if (ec && !std::filesystem::is_directory(parent)) {
      err = "创建数据库目录失败: " + parent.string() + ": " + ec.message();
      return false;
    }

    // 数据库必须位于本地文件系统（ext4/xfs/tmpfs 等），拒绝 NFS/SMB/CIFS/FUSE。
    std::filesystem::path probe = parent;
    while (!probe.empty() && !std::filesystem::exists(probe)) {
      probe = probe.parent_path();
    }
    if (probe.empty()) {
      probe = ".";
    }
    struct statfs sfs {};
    if (::statfs(probe.c_str(), &sfs) != 0) {
      err = std::string("statfs 失败: ") + std::strerror(errno);
      return false;
    }
    if (!isAllowedFsType(static_cast<long>(sfs.f_type))) {
      err = "拒绝在 NFS/SMB/CIFS/FUSE 等非本地文件系统上创建数据库: " +
        probe.string();
      return false;
    }

    const int flags = SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE |
      SQLITE_OPEN_FULLMUTEX;
    if (sqlite3_open_v2(path.c_str(), &db_, flags, nullptr) != SQLITE_OK) {
      err = std::string("sqlite3_open_v2 失败: ") +
        (db_ ? sqlite3_errmsg(db_) : "unknown");
      if (db_) {
        sqlite3_close(db_);
        db_ = nullptr;
      }
      return false;
    }

    if (!exec("PRAGMA journal_mode=WAL;", err) ||
      !exec("PRAGMA synchronous=NORMAL;", err) ||
      !exec("PRAGMA wal_autocheckpoint=0;", err) ||
      !exec("PRAGMA busy_timeout=" + std::to_string(busy_timeout_ms) + ";", err) ||
      !exec("PRAGMA foreign_keys=ON;", err) ||
      !exec("PRAGMA temp_store=MEMORY;", err) ||
      !exec("PRAGMA cache_size=-" + std::to_string(cache_size_kb) + ";", err))
    {
      close();
      return false;
    }

    const std::string jm = queryPragmaText("journal_mode");
    if (jm != "wal") {
      err = "SQLite 未启用 WAL，当前 journal_mode=" + jm;
      close();
      return false;
    }

    static const char * kSchema = R"SQL(
CREATE TABLE IF NOT EXISTS runs (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  started_at_ms INTEGER NOT NULL,
  finished_at_ms INTEGER NOT NULL,
  repeats INTEGER NOT NULL,
  dist_m REAL NOT NULL,
  scale REAL NOT NULL,
  status TEXT NOT NULL,
  summary TEXT NOT NULL,
  created_at_ms INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS stages (
  run_id INTEGER NOT NULL REFERENCES runs(id) ON DELETE CASCADE,
  run_idx INTEGER NOT NULL,
  stage_no INTEGER NOT NULL,
  name TEXT NOT NULL,
  target_desc TEXT NOT NULL,
  actual_desc TEXT NOT NULL,
  target_value REAL NOT NULL,
  actual_value REAL NOT NULL,
  unit TEXT NOT NULL,
  elapsed_s REAL NOT NULL,
  end_x REAL NOT NULL,
  end_y REAL NOT NULL,
  end_yaw_deg REAL NOT NULL,
  ok INTEGER NOT NULL,
  aborted INTEGER NOT NULL,
  PRIMARY KEY (run_id, run_idx, stage_no)
);
CREATE TABLE IF NOT EXISTS events (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts_ms INTEGER NOT NULL,
  run_id INTEGER REFERENCES runs(id) ON DELETE SET NULL,
  level TEXT NOT NULL,
  kind TEXT NOT NULL,
  detail TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS incidents (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  ts_ms INTEGER NOT NULL,
  run_id INTEGER REFERENCES runs(id) ON DELETE SET NULL,
  kind TEXT NOT NULL,
  detail TEXT NOT NULL,
  sample_count INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS samples (
  id INTEGER PRIMARY KEY AUTOINCREMENT,
  incident_id INTEGER NOT NULL REFERENCES incidents(id) ON DELETE CASCADE,
  run_id INTEGER REFERENCES runs(id) ON DELETE SET NULL,
  t_ms INTEGER NOT NULL,
  x REAL NOT NULL,
  y REAL NOT NULL,
  yaw_deg REAL NOT NULL,
  vx REAL NOT NULL,
  vy REAL NOT NULL,
  wz REAL NOT NULL,
  volt REAL NOT NULL,
  status INTEGER NOT NULL,
  cmd_vx REAL NOT NULL,
  cmd_vy REAL NOT NULL,
  cmd_wz REAL NOT NULL
);
CREATE INDEX IF NOT EXISTS idx_runs_started_at ON runs(started_at_ms);
CREATE INDEX IF NOT EXISTS idx_events_ts ON events(ts_ms);
PRAGMA user_version=1;
)SQL";

    if (!exec(kSchema, err)) {
      close();
      return false;
    }
    return true;
  }

  void close()
  {
    if (db_) {
      sqlite3_close(db_);
      db_ = nullptr;
    }
  }

  bool beginImmediate(std::string & err) {return exec("BEGIN IMMEDIATE;", err);}

  bool commit(std::string & err)
  {
    if (!sqlite3_get_autocommit(db_)) {
      return exec("COMMIT;", err);
    }
    return true;
  }

  void rollback()
  {
    if (db_ && !sqlite3_get_autocommit(db_)) {
      std::string ignored;
      exec("ROLLBACK;", ignored);
    }
  }

  bool insertRun(const RunRecordInput & in, int64_t * out_run_id, std::string & err)
  {
    if (!db_) {
      err = "数据库未打开";
      return false;
    }
    sqlite3_stmt * st = nullptr;
    const char * kRunInsert =
      "INSERT INTO runs(started_at_ms, finished_at_ms, repeats, dist_m, scale, "
      "status, summary, created_at_ms) VALUES(?,?,?,?,?,?,?,?);";
    if (sqlite3_prepare_v2(db_, kRunInsert, -1, &st, nullptr) != SQLITE_OK) {
      err = std::string("prepare runs: ") + sqlite3_errmsg(db_);
      return false;
    }
    const int64_t created = wallNowMs();
    bool ok =
      sqlite3_bind_int64(st, 1, in.started_at_ms) == SQLITE_OK &&
      sqlite3_bind_int64(st, 2, in.finished_at_ms) == SQLITE_OK &&
      sqlite3_bind_int(st, 3, in.repeats) == SQLITE_OK &&
      sqlite3_bind_double(st, 4, in.dist_m) == SQLITE_OK &&
      sqlite3_bind_double(st, 5, in.scale) == SQLITE_OK &&
      bindText(st, 6, in.status) &&
      bindText(st, 7, in.summary) &&
      sqlite3_bind_int64(st, 8, created) == SQLITE_OK;
    if (!ok) {
      err = std::string("bind runs: ") + sqlite3_errmsg(db_);
      sqlite3_finalize(st);
      return false;
    }
    const int rc = sqlite3_step(st);
    sqlite3_finalize(st);
    if (rc != SQLITE_DONE) {
      err = std::string("insert runs: ") + sqlite3_errmsg(db_);
      return false;
    }
    const int64_t run_id = sqlite3_last_insert_rowid(db_);
    if (out_run_id) {
      *out_run_id = run_id;
    }

    const char * kStageInsert =
      "INSERT INTO stages(run_id, run_idx, stage_no, name, target_desc, actual_desc, "
      "target_value, actual_value, unit, elapsed_s, end_x, end_y, end_yaw_deg, "
      "ok, aborted) VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?);";
    for (const auto & s : in.stages) {
      sqlite3_stmt * ss = nullptr;
      if (sqlite3_prepare_v2(db_, kStageInsert, -1, &ss, nullptr) != SQLITE_OK) {
        err = std::string("prepare stages: ") + sqlite3_errmsg(db_);
        return false;
      }
      bool sok =
        sqlite3_bind_int64(ss, 1, run_id) == SQLITE_OK &&
        sqlite3_bind_int(ss, 2, s.run_idx) == SQLITE_OK &&
        sqlite3_bind_int(ss, 3, s.stage_no) == SQLITE_OK &&
        bindText(ss, 4, s.name) &&
        bindText(ss, 5, s.target_desc) &&
        bindText(ss, 6, s.actual_desc) &&
        sqlite3_bind_double(ss, 7, s.target_value) == SQLITE_OK &&
        sqlite3_bind_double(ss, 8, s.actual_value) == SQLITE_OK &&
        bindText(ss, 9, s.unit) &&
        sqlite3_bind_double(ss, 10, s.elapsed_s) == SQLITE_OK &&
        sqlite3_bind_double(ss, 11, s.end_x) == SQLITE_OK &&
        sqlite3_bind_double(ss, 12, s.end_y) == SQLITE_OK &&
        sqlite3_bind_double(ss, 13, s.end_yaw_deg) == SQLITE_OK &&
        sqlite3_bind_int(ss, 14, s.ok ? 1 : 0) == SQLITE_OK &&
        sqlite3_bind_int(ss, 15, s.aborted ? 1 : 0) == SQLITE_OK;
      if (!sok) {
        err = std::string("bind stages: ") + sqlite3_errmsg(db_);
        sqlite3_finalize(ss);
        return false;
      }
      const int src = sqlite3_step(ss);
      sqlite3_finalize(ss);
      if (src != SQLITE_DONE) {
        err = std::string("insert stages: ") + sqlite3_errmsg(db_);
        return false;
      }
    }
    return true;
  }

  bool insertEvent(const EventRowInput & in, std::string & err)
  {
    if (!db_) {
      err = "数据库未打开";
      return false;
    }
    sqlite3_stmt * st = nullptr;
    const char * sql =
      "INSERT INTO events(ts_ms, run_id, level, kind, detail) VALUES(?,?,?,?,?);";
    if (sqlite3_prepare_v2(db_, sql, -1, &st, nullptr) != SQLITE_OK) {
      err = std::string("prepare events: ") + sqlite3_errmsg(db_);
      return false;
    }
    bool ok = sqlite3_bind_int64(st, 1, in.ts_ms) == SQLITE_OK;
    ok = ok && bindNullableRunId(st, 2, in.run_id, in.has_run_id);
    ok = ok && bindText(st, 3, in.level) && bindText(st, 4, in.kind) &&
      bindText(st, 5, in.detail);
    if (!ok) {
      err = std::string("bind events: ") + sqlite3_errmsg(db_);
      sqlite3_finalize(st);
      return false;
    }
    const int rc = sqlite3_step(st);
    sqlite3_finalize(st);
    if (rc != SQLITE_DONE) {
      err = std::string("insert events: ") + sqlite3_errmsg(db_);
      return false;
    }
    return true;
  }

  bool insertIncident(const IncidentInput & in, int64_t * out_id, std::string & err)
  {
    if (!db_) {
      err = "数据库未打开";
      return false;
    }
    sqlite3_stmt * st = nullptr;
    const char * sql =
      "INSERT INTO incidents(ts_ms, run_id, kind, detail, sample_count) "
      "VALUES(?,?,?,?,?);";
    if (sqlite3_prepare_v2(db_, sql, -1, &st, nullptr) != SQLITE_OK) {
      err = std::string("prepare incidents: ") + sqlite3_errmsg(db_);
      return false;
    }
    bool ok = sqlite3_bind_int64(st, 1, in.ts_ms) == SQLITE_OK;
    ok = ok && bindNullableRunId(st, 2, in.run_id, in.has_run_id);
    ok = ok && bindText(st, 3, in.kind) && bindText(st, 4, in.detail) &&
      sqlite3_bind_int(st, 5, static_cast<int>(in.samples.size())) == SQLITE_OK;
    if (!ok) {
      err = std::string("bind incidents: ") + sqlite3_errmsg(db_);
      sqlite3_finalize(st);
      return false;
    }
    const int rc = sqlite3_step(st);
    sqlite3_finalize(st);
    if (rc != SQLITE_DONE) {
      err = std::string("insert incidents: ") + sqlite3_errmsg(db_);
      return false;
    }
    const int64_t incident_id = sqlite3_last_insert_rowid(db_);
    if (out_id) {
      *out_id = incident_id;
    }

    const char * kSampleSql =
      "INSERT INTO samples(incident_id, run_id, t_ms, x, y, yaw_deg, vx, vy, wz, "
      "volt, status, cmd_vx, cmd_vy, cmd_wz) VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?);";
    for (const auto & s : in.samples) {
      sqlite3_stmt * ss = nullptr;
      if (sqlite3_prepare_v2(db_, kSampleSql, -1, &ss, nullptr) != SQLITE_OK) {
        err = std::string("prepare samples: ") + sqlite3_errmsg(db_);
        return false;
      }
      bool sok = sqlite3_bind_int64(ss, 1, incident_id) == SQLITE_OK;
      sok = sok && bindNullableRunId(ss, 2, in.run_id, in.has_run_id);
      sok = sok &&
        sqlite3_bind_int64(ss, 3, s.t_ms) == SQLITE_OK &&
        sqlite3_bind_double(ss, 4, s.x) == SQLITE_OK &&
        sqlite3_bind_double(ss, 5, s.y) == SQLITE_OK &&
        sqlite3_bind_double(ss, 6, s.yaw_deg) == SQLITE_OK &&
        sqlite3_bind_double(ss, 7, s.vx) == SQLITE_OK &&
        sqlite3_bind_double(ss, 8, s.vy) == SQLITE_OK &&
        sqlite3_bind_double(ss, 9, s.wz) == SQLITE_OK &&
        sqlite3_bind_double(ss, 10, s.volt) == SQLITE_OK &&
        sqlite3_bind_int(ss, 11, s.status) == SQLITE_OK &&
        sqlite3_bind_double(ss, 12, s.cmd_vx) == SQLITE_OK &&
        sqlite3_bind_double(ss, 13, s.cmd_vy) == SQLITE_OK &&
        sqlite3_bind_double(ss, 14, s.cmd_wz) == SQLITE_OK;
      if (!sok) {
        err = std::string("bind samples: ") + sqlite3_errmsg(db_);
        sqlite3_finalize(ss);
        return false;
      }
      const int src = sqlite3_step(ss);
      sqlite3_finalize(ss);
      if (src != SQLITE_DONE) {
        err = std::string("insert samples: ") + sqlite3_errmsg(db_);
        return false;
      }
    }
    return true;
  }

  // mode: SQLITE_CHECKPOINT_PASSIVE / TRUNCATE 等
  bool checkpoint(
    int mode, int * log_frames, int * checkpointed_frames, std::string & err)
  {
    if (!db_) {
      err = "数据库未打开";
      return false;
    }
    int lf = 0;
    int cf = 0;
    const int rc = sqlite3_wal_checkpoint_v2(db_, nullptr, mode, &lf, &cf);
    if (log_frames) {*log_frames = lf;}
    if (checkpointed_frames) {*checkpointed_frames = cf;}
    if (rc != SQLITE_OK) {
      err = std::string("wal_checkpoint(rc=") + std::to_string(rc) + "): " +
        sqlite3_errmsg(db_);
      return false;
    }
    return true;
  }

  std::uint64_t walSizeBytes() const
  {
    if (path_.empty()) {
      return 0;
    }
    std::error_code ec;
    const auto sz = std::filesystem::file_size(path_ + "-wal", ec);
    return ec ? 0 : static_cast<std::uint64_t>(sz);
  }

  std::string queryPragmaText(const std::string & pragma) const
  {
    if (!db_) {
      return {};
    }
    const std::string sql = "PRAGMA " + pragma + ";";
    sqlite3_stmt * st = nullptr;
    if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &st, nullptr) != SQLITE_OK) {
      return {};
    }
    std::string out;
    if (sqlite3_step(st) == SQLITE_ROW) {
      const unsigned char * txt = sqlite3_column_text(st, 0);
      if (txt) {
        out = reinterpret_cast<const char *>(txt);
      }
    }
    sqlite3_finalize(st);
    return out;
  }

  int queryPragmaInt(const std::string & pragma) const
  {
    if (!db_) {
      return 0;
    }
    const std::string sql = "PRAGMA " + pragma + ";";
    sqlite3_stmt * st = nullptr;
    if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &st, nullptr) != SQLITE_OK) {
      return 0;
    }
    int out = 0;
    if (sqlite3_step(st) == SQLITE_ROW) {
      out = sqlite3_column_int(st, 0);
    }
    sqlite3_finalize(st);
    return out;
  }

  bool queryInt(const std::string & sql, int64_t & out, std::string & err) const
  {
    if (!db_) {
      err = "数据库未打开";
      return false;
    }
    sqlite3_stmt * st = nullptr;
    if (sqlite3_prepare_v2(db_, sql.c_str(), -1, &st, nullptr) != SQLITE_OK) {
      err = std::string("prepare query: ") + sqlite3_errmsg(db_);
      return false;
    }
    bool ok = false;
    if (sqlite3_step(st) == SQLITE_ROW) {
      out = sqlite3_column_int64(st, 0);
      ok = true;
    } else {
      err = std::string("query failed: ") + sqlite3_errmsg(db_);
    }
    sqlite3_finalize(st);
    return ok;
  }

  std::string integrityCheck() const
  {
    if (!db_) {
      return "db not open";
    }
    sqlite3_stmt * st = nullptr;
    if (sqlite3_prepare_v2(db_, "PRAGMA integrity_check;", -1, &st, nullptr) !=
      SQLITE_OK)
    {
      return sqlite3_errmsg(db_);
    }
    std::string out;
    if (sqlite3_step(st) == SQLITE_ROW) {
      const unsigned char * txt = sqlite3_column_text(st, 0);
      if (txt) {
        out = reinterpret_cast<const char *>(txt);
      }
    }
    sqlite3_finalize(st);
    return out;
  }

private:
  static bool bindText(sqlite3_stmt * st, int idx, const std::string & value)
  {
    return sqlite3_bind_text(
      st, idx, value.c_str(), static_cast<int>(value.size()),
      SQLITE_TRANSIENT) == SQLITE_OK;
  }

  static bool bindNullableRunId(
    sqlite3_stmt * st, int idx, int64_t run_id, bool has_run_id)
  {
    if (!has_run_id || run_id < 0) {
      return sqlite3_bind_null(st, idx) == SQLITE_OK;
    }
    return sqlite3_bind_int64(st, idx, run_id) == SQLITE_OK;
  }

  bool exec(const std::string & sql, std::string & err)
  {
    if (!db_) {
      err = "数据库未打开";
      return false;
    }
    char * msg = nullptr;
    const int rc = sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &msg);
    if (rc != SQLITE_OK) {
      err = msg ? msg : sqlite3_errmsg(db_);
      if (msg) {
        sqlite3_free(msg);
      }
      return false;
    }
    if (msg) {
      sqlite3_free(msg);
    }
    return true;
  }

  sqlite3 * db_ = nullptr;
  std::string path_;
};

}  // namespace car_host

#endif  // CAR_HOST__RECORDER_DB_HPP_