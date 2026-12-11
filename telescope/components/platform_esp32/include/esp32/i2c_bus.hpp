/// @file
/// The I2C master bus the sensors share.

#pragma once

#include <driver/i2c_master.h>

namespace esp32
{

/// Create the I2C master bus on port 0, with the internal pull-ups. Call once; aborts on a
/// driver error.
///
/// @param[in] sdaGpio the GPIO wired to the data line.
/// @param[in] sclGpio the GPIO wired to the clock line.
///
/// @return the bus, which lives for the whole program.
i2c_master_bus_handle_t startI2cBus(int sdaGpio, int sclGpio);

} // namespace esp32
