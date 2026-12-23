/// @file
/// The ESP-IDF logger's output, captured for the log forwarder.

#pragma once

#include "core/hw/log_source.hpp"
#include "core/log/log_capture.hpp"

#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <span>

namespace esp32
{

/// Captures everything the firmware logs through `esp_log` into a fixed lock-free ring.
///
/// `install` hooks `esp_log_set_vprintf`. The hook runs in whichever task logs, so it never
/// blocks or allocates: it formats onto the caller's stack, pushes into the ring (dropping and
/// counting the line when the ring is full), and then calls the previous hook so the serial
/// console keeps working. A line logged from inside the hook itself is not captured again.
/// Give it static storage; only one instance can be installed.
class EspLogSource final : public core::LogSource
{
public:
  EspLogSource() = default;
  EspLogSource(const EspLogSource&) = delete;
  EspLogSource& operator=(const EspLogSource&) = delete;
  EspLogSource(EspLogSource&&) = delete;
  EspLogSource& operator=(EspLogSource&&) = delete;
  ~EspLogSource() override = default;

  /// Start capturing. Call once, early in `app_main`, from one task.
  void install();

  std::size_t drain(std::span<core::LogLine_t> out) override;

  [[nodiscard]] uint32_t lost() const override;

private:
  /// The `vprintf_like_t` given to `esp_log_set_vprintf`.
  ///
  /// @param[in] format printf format.
  /// @param[in] args its arguments.
  /// @return what the previous hook returned.
  static int hook(const char* format, va_list args);

  core::LogCapture m_capture; ///< Where the hook puts lines.
};

} // namespace esp32
