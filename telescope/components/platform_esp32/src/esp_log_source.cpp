/// @file
/// Capture of the ESP-IDF log output.

#include "esp32/esp_log_source.hpp"

#include <esp_log.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string_view>

namespace esp32
{

namespace
{

// The hook is a plain C callback, so its state is process-wide.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)

/// The installed source; null until `install`.
std::atomic<core::LogCapture*> capture{nullptr};

/// The hook that was installed before ours; null until `install`.
std::atomic<vprintf_like_t> previousHook{nullptr};

/// Set while this task is inside the hook, so a log line made by the hook is not captured.
thread_local bool inHook{false};

// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

} // namespace

void EspLogSource::install()
{
  capture.store(&m_capture);
  previousHook.store(esp_log_set_vprintf(&EspLogSource::hook));
}

std::size_t EspLogSource::drain(std::span<core::LogLine_t> out)
{
  return m_capture.drain(out);
}

uint32_t EspLogSource::lost() const
{
  return m_capture.lost();
}

/// @details Kept small because it runs on the stack of whichever task logs: one buffer of
/// `RAW_LOG_MAX` bytes, one `va_list` copy, no parsing. The ring parses on the network task.
int EspLogSource::hook(const char* format, va_list args)
{
  core::LogCapture* const ring{capture.load()};
  if (ring != nullptr && !inHook)
  {
    inHook = true;
    std::array<char, core::RAW_LOG_MAX> raw{};
    va_list copy;
    va_copy(copy, args); // `args` is still needed by the previous hook
    const int needed{std::vsnprintf(raw.data(), raw.size(), format, copy)};
    va_end(copy);
    if (needed >= 0)
    {
      const std::size_t length{std::min(static_cast<std::size_t>(needed), raw.size() - 1)};
      ring->push(std::string_view{raw.data(), length},
                 static_cast<std::size_t>(needed) >= raw.size());
    }
    inHook = false;
  }
  const vprintf_like_t previous{previousHook.load()};
  // cppcheck-suppress legacyUninitvar ; false positive: `load` initializes it.
  return previous != nullptr ? previous(format, args) : std::vprintf(format, args);
}

} // namespace esp32
