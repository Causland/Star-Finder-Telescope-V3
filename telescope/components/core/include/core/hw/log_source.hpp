/// @file
/// Hardware interface for the platform's captured log output.

#pragma once

#include "core/log/log_line.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace core
{

/// Log lines the platform captured from its own logging hook, oldest first.
///
/// The hook must not block its caller; when its buffer is full it drops the line and counts it.
class LogSource
{
public:
  LogSource() = default;
  LogSource(const LogSource&) = delete;
  LogSource& operator=(const LogSource&) = delete;
  LogSource(LogSource&&) = delete;
  LogSource& operator=(LogSource&&) = delete;

  /// Take buffered lines, oldest first.
  ///
  /// @param[out] out where to put the lines.
  /// @return how many lines were written to `out`; 0 if none are buffered.
  virtual std::size_t drain(std::span<LogLine_t> out) = 0;

  /// @return how many lines the hook could not buffer since boot. The forwarder reports only
  /// those lost while a client was connected.
  [[nodiscard]] virtual uint32_t lost() const = 0;

protected:
  ~LogSource() = default;
};

} // namespace core
