/// @file
/// Telemetry: builds the periodic state message from published snapshots.

#pragma once

#include "core/control/control_loop.hpp"
#include "core/link/link_snapshot.hpp"
#include "proto/telemetry.pb.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace core
{

/// Builds the telemetry message (docs/architecture/core/telemetry.md).
///
/// Pure: it reads only the snapshots it is given, so every field of one message describes the
/// same control tick. No I/O, no clock reads, no heap.
class Telemetry
{
public:
  /// Create a builder.
  ///
  /// @param[in] firmwareVersion the running image's version; truncated to fit the wire field.
  explicit Telemetry(std::string_view firmwareVersion);

  /// Build one message. Fields whose owner does not exist yet (GPS, config, log forwarder,
  /// OTA) stay unset.
  ///
  /// @param[in] control the control loop's snapshot; its tick's time stamps the message.
  /// @param[in] link the link's snapshot.
  /// @param[in] freeHeapBytes free heap, in bytes.
  ///
  /// @return the message.
  [[nodiscard]] starfinder_Telemetry assemble(const ControlSnapshot_t& control,
                                              const LinkSnapshot_t& link,
                                              uint32_t freeHeapBytes) const;

private:
  /// Terminated version string.
  std::array<char, sizeof(starfinder_SystemState::firmware_version)> m_firmwareVersion{};
};

/// Encode a message as one datagram, with no length prefix.
///
/// @param[in] message the message.
/// @param[out] out the buffer, large enough for any message.
///
/// @return the encoded bytes, a view into `out`; empty if encoding fails.
[[nodiscard]] std::span<const std::byte>
encodeTelemetry(const starfinder_Telemetry& message,
                std::span<std::byte, starfinder_Telemetry_size> out);

} // namespace core
