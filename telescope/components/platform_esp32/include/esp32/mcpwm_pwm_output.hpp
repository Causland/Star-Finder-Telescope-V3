/// @file
/// MCPWM implementation of core::PwmOutput for a hobby servo.

#pragma once

#include "core/hw/pwm_output.hpp"

#include <driver/mcpwm_prelude.h>
#include <esp_err.h>

#include <cstdint>

namespace esp32
{

/// Drives one servo's control line with 50 Hz pulses from an MCPWM generator.
///
/// Each output owns one MCPWM timer, operator, comparator and generator: a group has three
/// of each, so three outputs fit in one group. MCPWM rather than LEDC because the original
/// ESP32's LEDC blocks a duty write until the previous one latches (up to a 20 ms frame);
/// an MCPWM compare value is buffered and latched at the next frame without waiting.
class McpwmPwmOutput final : public core::PwmOutput
{
public:
  /// Describe the output; nothing is configured until `init`.
  ///
  /// @param[in] gpioNum the GPIO wired to the servo's control line.
  /// @param[in] groupId the MCPWM group to allocate from (0 or 1 on the ESP32).
  McpwmPwmOutput(int gpioNum, int groupId);

  /// Configure and start the timer and generator. Call once at startup, before any other
  /// method. The output starts stopped (no pulses).
  ///
  /// @return `ESP_OK`, or the MCPWM driver's error.
  [[nodiscard]] esp_err_t init();

  /// Set the pulse width; takes effect from the next 20 ms frame. Never blocks.
  ///
  /// @param[in] widthUs the pulse width, in µs; clamped to the 20 ms frame.
  void setPulseUs(uint32_t widthUs) override;

  /// Hold the line low at once: no pulses, so the servo is unpowered.
  void stop() override;

private:
  int m_gpioNum;                    ///< GPIO wired to the servo's control line.
  int m_groupId;                    ///< MCPWM group the parts come from.
  mcpwm_timer_handle_t m_timer{};   ///< Counts each 20 ms frame in µs.
  mcpwm_oper_handle_t m_operator{}; ///< Connects the timer to the comparator and generator.
  mcpwm_cmpr_handle_t m_compare{};  ///< Pulse width; latched at the start of each frame.
  mcpwm_gen_handle_t m_generator{}; ///< Drives the GPIO: high at frame start, low at compare.
  bool m_stopped{true};             ///< True while the line is forced low.
};

} // namespace esp32
