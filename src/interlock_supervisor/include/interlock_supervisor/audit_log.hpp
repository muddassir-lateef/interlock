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

#ifndef INTERLOCK_SUPERVISOR__AUDIT_LOG_HPP_
#define INTERLOCK_SUPERVISOR__AUDIT_LOG_HPP_

#include <cstdint>
#include <string>

#include "interlock_interfaces/msg/audit_record.hpp"

namespace interlock_supervisor
{

/// Append-only log of one trial, with one JSON object per line. Each record is on disk
/// before append() returns. Plans that share a trial continue the same file.
class AuditLog
{
public:
  /// Throws std::runtime_error if the file cannot be opened or was cut short.
  AuditLog(const std::string & directory, const std::string & trial_id);
  ~AuditLog();
  AuditLog(const AuditLog &) = delete;
  AuditLog & operator=(const AuditLog &) = delete;

  /// Set the record's sequence number and write it. Throws std::runtime_error on failure.
  void append(interlock_interfaces::msg::AuditRecord & record);

  /// True if the text is safe to use as a file name.
  static bool valid_trial_id(const std::string & trial_id);

private:
  int file_{-1};
  std::uint64_t next_{0};
};

}  // namespace interlock_supervisor

#endif  // INTERLOCK_SUPERVISOR__AUDIT_LOG_HPP_
