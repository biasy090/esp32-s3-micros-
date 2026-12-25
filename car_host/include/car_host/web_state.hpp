#ifndef CAR_HOST__WEB_STATE_HPP_
#define CAR_HOST__WEB_STATE_HPP_

#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string>

#include <nlohmann/json.hpp>

namespace car_host
{
namespace web
{

constexpr std::size_t kMaxBodyBytes = 16 * 1024;
constexpr int kMaxRepeats = 20;
constexpr double kMinDistM = 0.05;
constexpr double kMaxDistM = 2.0;
constexpr double kMinScale = 0.2;
constexpr double kMaxScale = 2.0;
constexpr double kMaxVxy = 0.6;
constexpr double kMaxWz = 2.0;
constexpr int kMinLeaseMs = 100;
constexpr int kMaxLeaseMs = 1000;
constexpr int kDefaultLeaseMs = 300;

struct MissionRequest
{
  int repeats = 1;
  double dist_m = 0.5;
  double scale = 1.0;
};

struct CmdRequest
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  int lease_ms = kDefaultLeaseMs;
};

template<typename T>
struct ParseResult
{
  bool ok = false;
  T value{};
  std::string field;
  std::string message;
};

namespace detail
{

inline bool isFiniteNumber(const nlohmann::json & j)
{
  return j.is_number() && std::isfinite(j.get<double>());
}

inline bool readNumber(
  const nlohmann::json & obj, const char * key, double & out,
  std::string & field, std::string & message)
{
  if (!obj.contains(key)) {
    return true;
  }
  const auto & j = obj.at(key);
  if (!isFiniteNumber(j)) {
    field = key;
    message = std::string(key) + " 必须是有限数字";
    return false;
  }
  out = j.get<double>();
  return true;
}

inline bool readInt(
  const nlohmann::json & obj, const char * key, int & out,
  std::string & field, std::string & message)
{
  if (!obj.contains(key)) {
    return true;
  }
  const auto & j = obj.at(key);
  if (!j.is_number_integer() && !j.is_number_unsigned()) {
    field = key;
    message = std::string(key) + " 必须是整数";
    return false;
  }
  const int64_t v = j.get<int64_t>();
  if (v < std::numeric_limits<int>::min() || v > std::numeric_limits<int>::max()) {
    field = key;
    message = std::string(key) + " 超出整数范围";
    return false;
  }
  out = static_cast<int>(v);
  return true;
}

inline bool parseObject(
  const std::string & body, nlohmann::json & out, std::string & message)
{
  if (body.size() > kMaxBodyBytes) {
    message = "请求体超过 16KB 限制";
    return false;
  }
  const auto first = body.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    out = nlohmann::json::object();
    return true;
  }
  try {
    out = nlohmann::json::parse(body);
  } catch (const std::exception & e) {
    message = std::string("JSON 解析失败: ") + e.what();
    return false;
  }
  if (!out.is_object()) {
    message = "请求体必须是 JSON 对象";
    return false;
  }
  return true;
}

inline std::string trimCopy(const std::string & s)
{
  const auto first = s.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return {};
  }
  const auto last = s.find_last_not_of(" \t\r\n");
  return s.substr(first, last - first + 1);
}

}  // namespace detail

inline ParseResult<MissionRequest> parseMissionRequest(const std::string & body)
{
  ParseResult<MissionRequest> r;
  nlohmann::json j;
  if (!detail::parseObject(body, j, r.message)) {
    r.field = "body";
    return r;
  }

  MissionRequest req;
  if (!detail::readInt(j, "repeats", req.repeats, r.field, r.message)) {
    return r;
  }
  if (req.repeats < 1 || req.repeats > kMaxRepeats) {
    r.field = "repeats";
    r.message = "repeats 必须在 1..20 之间";
    return r;
  }
  if (!detail::readNumber(j, "dist_m", req.dist_m, r.field, r.message)) {
    return r;
  }
  if (req.dist_m < kMinDistM || req.dist_m > kMaxDistM) {
    r.field = "dist_m";
    r.message = "dist_m 必须在 0.05..2.0 之间";
    return r;
  }
  if (!detail::readNumber(j, "scale", req.scale, r.field, r.message)) {
    return r;
  }
  if (req.scale < kMinScale || req.scale > kMaxScale) {
    r.field = "scale";
    r.message = "scale 必须在 0.2..2.0 之间";
    return r;
  }

  r.ok = true;
  r.value = req;
  return r;
}

inline ParseResult<CmdRequest> parseCmdRequest(const std::string & body)
{
  ParseResult<CmdRequest> r;
  nlohmann::json j;
  if (!detail::parseObject(body, j, r.message)) {
    r.field = "body";
    return r;
  }

  CmdRequest req;
  if (!detail::readNumber(j, "vx", req.vx, r.field, r.message) ||
    !detail::readNumber(j, "vy", req.vy, r.field, r.message) ||
    !detail::readNumber(j, "wz", req.wz, r.field, r.message) ||
    !detail::readInt(j, "lease_ms", req.lease_ms, r.field, r.message))
  {
    return r;
  }
  if (std::fabs(req.vx) > kMaxVxy) {
    r.field = "vx";
    r.message = "vx 必须在 -0.6..0.6 之间";
    return r;
  }
  if (std::fabs(req.vy) > kMaxVxy) {
    r.field = "vy";
    r.message = "vy 必须在 -0.6..0.6 之间";
    return r;
  }
  if (std::fabs(req.wz) > kMaxWz) {
    r.field = "wz";
    r.message = "wz 必须在 -2.0..2.0 之间";
    return r;
  }
  if (req.lease_ms < kMinLeaseMs || req.lease_ms > kMaxLeaseMs) {
    r.field = "lease_ms";
    r.message = "lease_ms 必须在 100..1000 之间";
    return r;
  }
  r.ok = true;
  r.value = req;
  return r;
}

// 解析整数查询参数（如 last=20）。非法输入返回 false，不抛异常。
inline bool parseBoundedInt(
  const std::string & text, int default_value, int min_value, int max_value,
  int & out)
{
  const std::string s = detail::trimCopy(text);
  if (s.empty()) {
    out = default_value;
    return true;
  }
  int64_t value = 0;
  for (char c : s) {
    if (c < '0' || c > '9') {
      return false;
    }
    value = value * 10 + static_cast<int64_t>(c - '0');
    if (value > max_value) {
      return false;
    }
  }
  if (value < min_value) {
    return false;
  }
  out = static_cast<int>(value);
  return true;
}

inline bool parsePositiveId(const std::string & text, int64_t & out)
{
  const std::string s = detail::trimCopy(text);
  if (s.empty()) {
    return false;
  }
  int64_t value = 0;
  for (char c : s) {
    if (c < '0' || c > '9') {
      return false;
    }
    if (value > (std::numeric_limits<int64_t>::max() - 9) / 10) {
      return false;
    }
    value = value * 10 + static_cast<int64_t>(c - '0');
  }
  if (value <= 0) {
    return false;
  }
  out = value;
  return true;
}

}  // namespace web
}  // namespace car_host

#endif  // CAR_HOST__WEB_STATE_HPP_