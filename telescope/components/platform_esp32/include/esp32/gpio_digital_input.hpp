/// @file
/// GPIO implementation of core::DigitalInput for a limit switch.

#pragma once

#include "core/hw/digital_input.hpp"

#include <esp_err.h>

namespace esp32
{

/// Reads one limit switch wired from a GPIO to ground.
///
/// The pin is an input with the internal pull-up, so it reads high while the switch is open
/// and low while it is pressed. GPIO 34 to 39 have no internal pull-up and need an external
/// one.
class GpioDigitalInput final : public core::DigitalInput
{
public:
  /// Describe the input; nothing is configured until `init`.
  ///
  /// @param[in] gpioNum the GPIO wired to the switch.
  explicit GpioDigitalInput(int gpioNum);

  /// Configure the pin as an input with pull-up. Call once at startup, before `active`.
  ///
  /// @return `ESP_OK`, or the GPIO driver's error.
  [[nodiscard]] esp_err_t init();

  /// @copydoc core::DigitalInput::active
  [[nodiscard]] bool active() override;

private:
  int m_gpioNum; ///< GPIO wired to the switch.
};

} // namespace esp32
