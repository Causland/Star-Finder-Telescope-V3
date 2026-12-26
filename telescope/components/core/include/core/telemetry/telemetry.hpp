/// @file
/// Telemetry: decides when the periodic state message is due and builds it from snapshots.

#pragma once

#include "core/camera/camera_service.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/gps/gps.hpp"
#include "core/link/link_snapshot.hpp"
#include "core/ota/ota_session.hpp"
#include "proto/telemetry.pb.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

namespace core
{

/// @name Telemetry rates
/// The accepted range, in messages per second. The rate at boot comes from the config
/// (`network.telemetry_rate_hz`).
/// @{
inline constexpr float MIN_TELEMETRY_RATE_HZ{1.0F};
inline constexpr float MAX_TELEMETRY_RATE_HZ{50.0F};
/// @}

/// What a telemetry message says besides the control loop's state.
struct TelemetryInputs_t
{
  LinkSnapshot_t link{};                      ///< The link's snapshot.
  ConfigSnapshot_t config{};                  ///< The config store's snapshot.
  std::optional<GpsFix_t> gps = std::nullopt; ///< The GPS fix; without one the message has none.
  uint32_t freeHeapBytes{};                   ///< Free heap, in bytes.
  uint32_t logLinesDropped{};                 ///< Log lines lost, from `LogForwarder::dropped()`.
  OtaSnapshot_t ota{};                        ///< The OTA session's snapshot.
  CameraSnapshot_t camera{};                  ///< The camera service's snapshot.
};

/// Paces and builds the telemetry message (docs/architecture/core/telemetry.md).
///
/// It reads only the snapshots it is given, so every field of one message describes the same
/// control tick. No I/O, no clock reads, no heap. Not thread-safe.
class Telemetry
{
public:
  /// Create a builder with its first message due.
  ///
  /// @param[in] firmwareVersion the running image's version; truncated to fit the wire field.
  /// @param[in] rateHz messages per second, in [`MIN_TELEMETRY_RATE_HZ`,
  ///            `MAX_TELEMETRY_RATE_HZ`] (asserted; the config store validates it).
  Telemetry(std::string_view firmwareVersion, float rateHz);

  /// Whether a message is due now. A true answer uses up the period; a late call gets one
  /// message, not one per missed period.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return true once per period.
  [[nodiscard]] bool due(uint64_t nowUs);

  /// Change the rate, starting with the period already running.
  ///
  /// @param[in] rateHz messages per second, in [`MIN_TELEMETRY_RATE_HZ`,
  ///            `MAX_TELEMETRY_RATE_HZ`].
  ///
  /// @return nothing, or the name of the bad request field; the rate is then unchanged.
  [[nodiscard]] std::expected<void, std::string_view> setRate(float rateHz);

  /// @copydoc m_rateHz
  [[nodiscard]] float rateHz() const;

  /// Build one message.
  ///
  /// @param[in] control the control loop's snapshot; its tick's time stamps the message.
  /// @param[in] inputs everything else the message says.
  ///
  /// @return the message.
  [[nodiscard]] starfinder_Telemetry assemble(const ControlSnapshot_t& control,
                                              const TelemetryInputs_t& inputs) const;

private:
  /// Terminated version string.
  std::array<char, sizeof(starfinder_SystemState::firmware_version)> m_firmwareVersion{};
  float m_rateHz;                   ///< Messages per second.
  std::optional<uint64_t> m_lastUs; ///< When the last message was due, in µs, or none.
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
