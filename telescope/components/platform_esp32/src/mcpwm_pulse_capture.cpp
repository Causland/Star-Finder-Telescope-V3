/// @file
/// MCPWM capture implementation of core::PulseCapture for the Feedback 360 signal.

#include "esp32/mcpwm_pulse_capture.hpp"

#include <esp_attr.h>
#include <esp_check.h>
#include <esp_timer.h>

namespace esp32
{
namespace
{
/// Log tag for this driver.
constexpr const char* TAG{"mcpwm_capture"};
} // namespace

McpwmPulseCapture::McpwmPulseCapture(int gpioNum, mcpwm_cap_timer_handle_t timer)
    : m_gpioNum{gpioNum}, m_timer{timer}
{
}

// NOLINTBEGIN(misc-const-correctness): ESP_RETURN_ON_ERROR declares a non-const local.
esp_err_t McpwmPulseCapture::init()
{
  ESP_RETURN_ON_ERROR(mcpwm_capture_timer_get_resolution(m_timer, &m_resolutionHz), TAG,
                      "get timer resolution");

  mcpwm_capture_channel_config_t config{};
  config.gpio_num = m_gpioNum;
  config.prescale = 1;
  config.flags.pos_edge = 1;
  config.flags.neg_edge = 1;
  ESP_RETURN_ON_ERROR(mcpwm_new_capture_channel(m_timer, &config, &m_channel), TAG,
                      "new capture channel");

  const mcpwm_capture_event_callbacks_t callbacks{.on_cap = &McpwmPulseCapture::onCapture};
  ESP_RETURN_ON_ERROR(mcpwm_capture_channel_register_event_callbacks(m_channel, &callbacks, this),
                      TAG, "register callbacks");
  return mcpwm_capture_channel_enable(m_channel);
}
// NOLINTEND(misc-const-correctness)

std::optional<core::PulseSample_t> McpwmPulseCapture::latest()
{
  portENTER_CRITICAL(&m_lock);
  const bool haveLatest{m_haveLatest};
  const Period_t period{m_latest};
  portEXIT_CRITICAL(&m_lock);
  if (!haveLatest)
  {
    return std::nullopt;
  }
  return core::PulseSample_t{.highUs = countsToUs(period.highCounts),
                             .periodUs = countsToUs(period.periodCounts),
                             .atUs = period.atUs};
}

bool IRAM_ATTR McpwmPulseCapture::onCapture(mcpwm_cap_channel_handle_t /*channel*/,
                                            const mcpwm_capture_event_data_t* data, void* context)
{
  static_cast<McpwmPulseCapture*>(context)->onEdge(*data);
  return false;
}

/// @details Edge counts come from hardware and are exact. The falling edge's telescope
/// time is read when its interrupt runs, a few µs late; that only matters for staleness
/// and the turn-ambiguity gap, which work in milliseconds. Unsigned subtraction handles
/// the 32-bit capture timer wrapping (every ~54 s at 80 MHz).
///
/// Runs while flash is unavailable: it calls only IRAM code, and leaves the conversion to
/// µs to `latest`.
void IRAM_ATTR McpwmPulseCapture::onEdge(const mcpwm_capture_event_data_t& data)
{
  if (data.cap_edge == MCPWM_CAP_EDGE_NEG)
  {
    if (m_haveRise)
    {
      m_fallCount = data.cap_value;
      m_fallAtUs = static_cast<uint64_t>(esp_timer_get_time());
      m_haveFall = true;
    }
    return;
  }

  if (m_haveRise && m_haveFall)
  {
    portENTER_CRITICAL_ISR(&m_lock);
    m_latest.highCounts = m_fallCount - m_riseCount;
    m_latest.periodCounts = data.cap_value - m_riseCount;
    m_latest.atUs = m_fallAtUs;
    m_haveLatest = true;
    portEXIT_CRITICAL_ISR(&m_lock);
  }
  m_riseCount = data.cap_value;
  m_haveRise = true;
  m_haveFall = false;
}

uint32_t McpwmPulseCapture::countsToUs(uint32_t counts) const
{
  return static_cast<uint32_t>(
      ((static_cast<uint64_t>(counts) * 1'000'000U) + (m_resolutionHz / 2)) / m_resolutionHz);
}

} // namespace esp32
