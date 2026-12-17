/// @file
/// UART implementation of core::ByteStream for the GPS receiver.

#pragma once

#include "core/hw/byte_stream.hpp"

#include <esp_err.h>

#include <cstddef>
#include <span>

namespace esp32
{

/// Receives from UART2 at 9600 baud, 8N1: the BN-180's defaults. Sends nothing.
///
/// The UART driver's interrupt fills a buffer, which `read` empties.
class UartByteStream final : public core::ByteStream
{
public:
  /// Describe the input; nothing is configured until `init`.
  ///
  /// @param[in] rxGpio the GPIO wired to the receiver's TX pin.
  explicit UartByteStream(int rxGpio);

  /// Install the UART driver and configure the pin, with its pull-up so that an unwired pin
  /// stays quiet. Call once at startup, before `read`.
  ///
  /// @return `ESP_OK`, or the driver's error.
  [[nodiscard]] esp_err_t init();

  /// @copydoc core::ByteStream::read
  [[nodiscard]] std::size_t read(std::span<std::byte> out) override;

private:
  int m_rxGpio; ///< GPIO wired to the receiver's TX pin.
};

} // namespace esp32
