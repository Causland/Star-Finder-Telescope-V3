/// @file
/// UART implementation of core::ByteStream for the GPS receiver.

#include "esp32/uart_byte_stream.hpp"

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_check.h>

#include <cstddef>
#include <cstdint>
#include <span>

namespace esp32
{
namespace
{
/// Log tag for the driver's errors.
constexpr const char* TAG{"uart_byte_stream"};

/// The UART used; UART0 is the console.
constexpr uart_port_t PORT{UART_NUM_2};

/// The receiver's baud rate.
constexpr int BAUD{9600};

/// Receive buffer, in bytes: about one second at `BAUD`.
constexpr int RX_BUFFER_BYTES{1024};

/// Bytes in the 128-byte hardware FIFO that raise the interrupt. The interrupt cannot run while
/// flash is written; the other 64 bytes last 66 ms at `BAUD`, and the worst measured config
/// save takes 27 ms.
constexpr int RX_FULL_THRESHOLD{64};
} // namespace

UartByteStream::UartByteStream(int rxGpio) : m_rxGpio{rxGpio} {}

// NOLINTNEXTLINE(readability-make-member-function-const): configures the UART it reads.
esp_err_t UartByteStream::init()
{
  uart_config_t config{};
  config.baud_rate = BAUD;
  config.data_bits = UART_DATA_8_BITS;
  config.parity = UART_PARITY_DISABLE;
  config.stop_bits = UART_STOP_BITS_1;
  config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  config.source_clk = UART_SCLK_DEFAULT;
  ESP_RETURN_ON_ERROR(uart_driver_install(PORT, RX_BUFFER_BYTES, 0, 0, nullptr, 0), TAG,
                      "driver install");
  ESP_RETURN_ON_ERROR(uart_param_config(PORT, &config), TAG, "configure");
  ESP_RETURN_ON_ERROR(
      uart_set_pin(PORT, UART_PIN_NO_CHANGE, m_rxGpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE), TAG,
      "set pin");
  ESP_RETURN_ON_ERROR(gpio_pullup_en(static_cast<gpio_num_t>(m_rxGpio)), TAG, "pull-up");
  return uart_set_rx_full_threshold(PORT, RX_FULL_THRESHOLD);
}

std::size_t UartByteStream::read(std::span<std::byte> out)
{
  const int count{uart_read_bytes(PORT, out.data(), static_cast<uint32_t>(out.size()), 0)};
  return count > 0 ? static_cast<std::size_t>(count) : 0;
}

} // namespace esp32
