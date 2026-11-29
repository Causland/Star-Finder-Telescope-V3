/// @file
/// MCPWM capture implementation of core::PulseCapture for the Feedback 360 signal.

#include "esp32/mcpwm_pulse_capture.hpp"

#include <esp_timer.h>

namespace esp32
{

McpwmPulseCapture::McpwmPulseCapture(int gpioNum, mcpwm_cap_timer_handle_t timer)
    : m_gpioNum{gpioNum}, m_timer{timer}
{
}

esp_err_t McpwmPulseCapture::init()
{
  if (const esp_err_t err{mcpwm_capture_timer_get_resolution(m_timer, &m_resolutionHz)};
      err != ESP_OK)
  {
    return err;
  }

  mcpwm_capture_channel_config_t config{};
  config.gpio_num = m_gpioNum;
  config.prescale = 1;
  config.flags.pos_edge = 1;
  config.flags.neg_edge = 1;
  if (const esp_err_t err{mcpwm_new_capture_channel(m_timer, &config, &m_channel)}; err != ESP_OK)
  {
    return err;
  }

  const mcpwm_capture_event_callbacks_t callbacks{.on_cap = &McpwmPulseCapture::onCapture};
  if (const esp_err_t err{
          mcpwm_capture_channel_register_event_callbacks(m_channel, &callbacks, this)};
      err != ESP_OK)
  {
    return err;
  }
  return mcpwm_capture_channel_enable(m_channel);
}

std::optional<core::PulseSample_t> McpwmPulseCapture::latest()
{
  portENTER_CRITICAL(&m_lock);
  const std::optional<core::PulseSample_t> sample{m_latest};
  portEXIT_CRITICAL(&m_lock);
  return sample;
}

bool McpwmPulseCapture::onCapture(mcpwm_cap_channel_handle_t /*channel*/,
                                  const mcpwm_capture_event_data_t* data, void* context)
{
  static_cast<McpwmPulseCapture*>(context)->onEdge(*data);
  return false;
}

/// @details Edge counts come from hardware and are exact. The falling edge's telescope
/// time is read when its interrupt runs, a few µs late; that only matters for staleness
/// and the turn-ambiguity gap, which work in milliseconds. Unsigned subtraction handles
/// the 32-bit capture timer wrapping (every ~54 s at 80 MHz).
void McpwmPulseCapture::onEdge(const mcpwm_capture_event_data_t& data)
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
    const core::PulseSample_t sample{.highUs = countsToUs(m_fallCount - m_riseCount),
                                     .periodUs = countsToUs(data.cap_value - m_riseCount),
                                     .atUs = m_fallAtUs};
    portENTER_CRITICAL_ISR(&m_lock);
    m_latest = sample;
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
