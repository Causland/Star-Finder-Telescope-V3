/// @file
/// MCPWM capture implementation of core::PulseCapture for the Feedback 360 signal.

#pragma once

#include "core/hw/pulse_capture.hpp"

#include <driver/mcpwm_cap.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>

#include <cstdint>
#include <optional>

namespace esp32
{

/// Times both edges of one feedback signal in hardware and keeps the latest full period.
///
/// A period runs from one rising edge to the next; the high time is rising edge to
/// falling edge. The capture interrupt stores each completed period; `latest` copies it.
class McpwmPulseCapture final : public core::PulseCapture
{
public:
  /// Describe the capture; nothing is configured until `init`.
  ///
  /// @param[in] gpioNum the GPIO wired to the servo's feedback line.
  /// @param[in] timer the MCPWM capture timer of the group to use; shared by up to three
  ///                  channels. The caller enables and starts it after every `init`.
  McpwmPulseCapture(int gpioNum, mcpwm_cap_timer_handle_t timer);

  /// Create the capture channel and start listening. Call once at startup.
  ///
  /// @return `ESP_OK`, or the MCPWM driver's error.
  [[nodiscard]] esp_err_t init();

  /// Get the most recent complete period.
  ///
  /// @return the newest sample, or `std::nullopt` if no full period has been captured
  ///         since startup. The same sample is returned until a newer one completes.
  [[nodiscard]] std::optional<core::PulseSample_t> latest() override;

private:
  /// Capture interrupt entry point; forwards to `onEdge`.
  ///
  /// @param[in] channel the channel that captured.
  /// @param[in] data the captured edge and timer count.
  /// @param[in] context the McpwmPulseCapture that registered the callback.
  ///
  /// @return false: no task needs to be woken.
  static bool onCapture(mcpwm_cap_channel_handle_t channel, const mcpwm_capture_event_data_t* data,
                        void* context);

  /// Record one edge; on a rising edge after a full period, publish that period.
  ///
  /// @param[in] data the captured edge and timer count.
  void onEdge(const mcpwm_capture_event_data_t& data);

  /// Convert capture timer counts to µs, rounded.
  ///
  /// @param[in] counts a duration in capture timer counts.
  ///
  /// @return the duration, in µs.
  [[nodiscard]] uint32_t countsToUs(uint32_t counts) const;

  int m_gpioNum;                          ///< GPIO wired to the feedback line.
  mcpwm_cap_timer_handle_t m_timer;       ///< Shared capture timer.
  mcpwm_cap_channel_handle_t m_channel{}; ///< This signal's capture channel.
  uint32_t m_resolutionHz{};              ///< Capture timer counts per second.

  // Written only by the capture interrupt.
  bool m_haveRise{};      ///< True once a rising edge has been seen.
  bool m_haveFall{};      ///< True once a falling edge followed the last rising edge.
  uint32_t m_riseCount{}; ///< Timer count at the last rising edge.
  uint32_t m_fallCount{}; ///< Timer count at the falling edge after it.
  uint64_t m_fallAtUs{};  ///< Telescope time when that falling edge was handled, in µs.

  // Shared between the interrupt and `latest`, under `m_lock`.
  portMUX_TYPE m_lock = portMUX_INITIALIZER_UNLOCKED; ///< Guards `m_latest`.
  std::optional<core::PulseSample_t> m_latest;        ///< Last complete period.
};

} // namespace esp32
