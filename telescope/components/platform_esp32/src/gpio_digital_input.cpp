/// @file
/// GPIO implementation of core::DigitalInput for a limit switch.

#include "esp32/gpio_digital_input.hpp"

#include <driver/gpio.h>

#include <cstdint>

namespace esp32
{

GpioDigitalInput::GpioDigitalInput(int gpioNum) : m_gpioNum{gpioNum} {}

// NOLINTNEXTLINE(readability-make-member-function-const): configures the pin it reads.
esp_err_t GpioDigitalInput::init()
{
  gpio_config_t config{};
  config.pin_bit_mask = uint64_t{1} << m_gpioNum;
  config.mode = GPIO_MODE_INPUT;
  config.pull_up_en = GPIO_PULLUP_ENABLE;
  config.pull_down_en = GPIO_PULLDOWN_DISABLE;
  config.intr_type = GPIO_INTR_DISABLE;
  return gpio_config(&config);
}

bool GpioDigitalInput::active()
{
  // The switch connects the pin to ground: low means pressed.
  return gpio_get_level(static_cast<gpio_num_t>(m_gpioNum)) == 0;
}

} // namespace esp32
