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

/// The installed source; null until `install`.
std::atomic<core::LogCapture*> s_capture{nullptr};

/// The hook that was installed before ours; null until `install`.
std::atomic<vprintf_like_t> s_previous{nullptr};

/// Set while this task is inside the hook, so a log line made by the hook is not captured.
thread_local bool t_inHook{false};

} // namespace

void EspLogSource::install()
{
  s_capture.store(&m_capture);
  s_previous.store(esp_log_set_vprintf(&EspLogSource::hook));
}

std::size_t EspLogSource::drain(std::span<core::LogLine_t> out)
{
  return m_capture.drain(out);
}

uint32_t EspLogSource::lost() const
{
  return m_capture.lost();
}

int EspLogSource::hook(const char* format, va_list args)
{
  core::LogCapture* capture{s_capture.load()};
  if (capture != nullptr && !t_inHook)
  {
    t_inHook = true;
    std::array<char, core::RAW_LOG_MAX> raw{};
    va_list copy;
    va_copy(copy, args); // `args` is still needed by the previous hook
    const int needed{std::vsnprintf(raw.data(), raw.size(), format, copy)};
    va_end(copy);
    if (needed >= 0)
    {
      const std::size_t length{std::min(static_cast<std::size_t>(needed), raw.size() - 1)};
      capture->push(std::string_view{raw.data(), length},
                    static_cast<std::size_t>(needed) >= raw.size());
    }
    t_inHook = false;
  }
  const vprintf_like_t previous{s_previous.load()};
  return previous != nullptr ? previous(format, args) : std::vprintf(format, args);
}

} // namespace esp32
