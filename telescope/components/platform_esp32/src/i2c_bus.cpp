/// @file
/// The I2C master bus the sensors share.

#include "esp32/i2c_bus.hpp"

#include <esp_err.h>

namespace esp32
{

// NOLINTBEGIN(misc-const-correctness): ESP_ERROR_CHECK declares a non-const local.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): called once, in the composition root.
i2c_master_bus_handle_t startI2cBus(int sdaGpio, int sclGpio)
{
  i2c_master_bus_config_t config{};
  config.i2c_port = I2C_NUM_0;
  config.sda_io_num = static_cast<gpio_num_t>(sdaGpio);
  config.scl_io_num = static_cast<gpio_num_t>(sclGpio);
  config.clk_source = I2C_CLK_SRC_DEFAULT;
  config.glitch_ignore_cnt = 7;
  config.flags.enable_internal_pullup = true;
  i2c_master_bus_handle_t bus{};
  ESP_ERROR_CHECK(i2c_new_master_bus(&config, &bus));
  return bus;
}
// NOLINTEND(misc-const-correctness)

} // namespace esp32
