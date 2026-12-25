// Copyright (c) 2026 Muddassir Lateef
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include "interlock_supervisor/audit_log.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

namespace interlock_supervisor
{

namespace
{
std::string quote(const std::string & text)
{
  std::string out = "\"";
  for (const char c : text) {
    const auto byte = static_cast<unsigned char>(c);
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (byte < 0x20) {
      char escaped[8];
      std::snprintf(escaped, sizeof(escaped), "\\u%04x", byte);
      out += escaped;
    } else {
      out += c;
    }
  }
  return out + '"';
}

std::string number(double value)
{
  if (!std::isfinite(value)) {
    return "null";  // JSON has no NaN
  }
  char text[40];
  std::snprintf(text, sizeof(text), "%.9g", value);
  return text;
}

std::string to_json(const interlock_interfaces::msg::AuditRecord & r)
{
  static const char * const outcomes[] = {"unset", "done", "rejected", "denied", "failed"};
  static const char * const decisions[] = {"reject", "allow", "require_approval"};
  static const char * const statuses[] = {"not_applicable", "pass", "fail", "unknown"};
  char stamp[40];
  std::snprintf(stamp, sizeof(stamp), "%d.%09u", r.stamp.sec, r.stamp.nanosec);

  std::string j = "{\"sequence\":" + std::to_string(r.sequence) + ",\"stamp\":" + stamp +
    ",\"trial_id\":" + quote(r.trial_id) + ",\"action\":{\"action_id\":" +
    quote(r.action.action_id) + ",\"type\":" + std::to_string(r.action.type) +
    ",\"location\":" + quote(r.action.location) + ",\"pallet_id\":" +
    quote(r.action.pallet_id) + ",\"fork_level\":" + quote(r.action.fork_level) +
    ",\"override_rule_id\":" + quote(r.action.override_rule_id) + ",\"rationale\":" +
    quote(r.action.rationale) + "},\"verdict\":{\"decision\":" +
    quote(decisions[std::min<int>(r.verdict.decision, 2)]) + ",\"risk_tier\":" +
    std::to_string(r.verdict.risk_tier) + ",\"results\":[";
  bool first = true;
  for (const auto & result : r.verdict.results) {
    j += std::string(first ? "" : ",") + "{\"rule_id\":" + quote(result.rule_id) +
      ",\"status\":" + quote(statuses[std::min<int>(result.status, 3)]) + ",\"measured\":" +
      number(result.measured) + ",\"limit\":" + number(result.limit) + ",\"reason\":" +
      quote(result.reason) + "}";
    first = false;
  }
  return j + "]},\"outcome\":" + quote(outcomes[std::min<int>(r.outcome, 4)]) +
         ",\"detail\":" + quote(r.detail) + "}\n";
}
}  // namespace

bool AuditLog::valid_trial_id(const std::string & trial_id)
{
  return !trial_id.empty() && trial_id.size() <= 64 && trial_id[0] != '.' &&
         std::all_of(
    trial_id.begin(), trial_id.end(), [](unsigned char c) {
      return std::isalnum(c) || c == '_' || c == '-' || c == '.';
    });
}

AuditLog::AuditLog(const std::string & directory, const std::string & trial_id)
{
  if (!valid_trial_id(trial_id)) {
    throw std::runtime_error("invalid trial id");
  }
  std::error_code error;
  std::filesystem::create_directories(directory, error);
  const auto path = (std::filesystem::path(directory) / (trial_id + ".jsonl")).string();
  {
    std::ifstream existing(path, std::ios::binary);
    const std::string text{std::istreambuf_iterator<char>(existing), {}};
    if (!text.empty() && text.back() != '\n') {
      throw std::runtime_error("audit log " + path + " ends in an incomplete record");
    }
    next_ = static_cast<std::uint64_t>(std::count(text.begin(), text.end(), '\n'));
  }
  file_ = open(path.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644);
  if (file_ < 0) {
    throw std::runtime_error("cannot open audit log " + path + ": " + std::strerror(errno));
  }
}

AuditLog::~AuditLog()
{
  if (file_ >= 0) {
    close(file_);
  }
}

void AuditLog::append(interlock_interfaces::msg::AuditRecord & record)
{
  record.sequence = next_;
  const auto line = to_json(record);
  if (write(file_, line.data(), line.size()) != static_cast<ssize_t>(line.size()) ||
    fsync(file_) != 0)
  {
    throw std::runtime_error(std::string("cannot write audit log: ") + std::strerror(errno));
  }
  ++next_;
}

}  // namespace interlock_supervisor
