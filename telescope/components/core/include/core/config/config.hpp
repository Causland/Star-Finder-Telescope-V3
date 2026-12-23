/// @file
/// The telescope's tunable configuration: merging a partial change, validating against the
/// hard bounds, and converting to the wire `Config` message.

#pragma once

#include "core/control/control_loop.hpp"
#include "core/gps/gps.hpp"
#include "core/log/log_line.hpp"
#include "proto/command.pb.h"
#include "proto/config.pb.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>

namespace core
{

/// Values the network side reads once, at boot.
struct NetworkConfig_t
{
  float telemetryRateHz{};         ///< Telemetry messages per second at boot.
  uint64_t linkSilenceTimeoutUs{}; ///< Silence after which the link is lost, in µs.
};

/// Log forwarder settings, read once at boot. The defaults apply when a stored blob or an
/// aggregate initializer leaves the section out.
struct LogForwarderConfig_t
{
  starfinder_LogLevel minLevel{starfinder_LogLevel_LOG_LEVEL_INFO}; ///< Least severe level sent.
  uint32_t linesPerStep{16};                                        ///< Most lines sent per pass.
};

/// The log level a wire level stands for.
///
/// @param[in] level a valid wire level (not `LOG_LEVEL_UNSPECIFIED`; validation rejects it).
///
/// @return the core level; Info for an unknown value.
[[nodiscard]] LogLevel toCoreLevel(starfinder_LogLevel level);

/// Every tunable value.
struct Config_t
{
  ControlLoopConfig_t control;       ///< The control tick's sections.
  NetworkConfig_t network;           ///< The network side's values.
  GpsConfig_t gps;                   ///< The GPS's values; read once, at boot.
  LogForwarderConfig_t logForwarder; ///< The log forwarder's values; read once, at boot.
};

/// Longest field path plus its terminator: what `Rejected.detail` holds.
inline constexpr std::size_t FIELD_PATH_SIZE{sizeof(starfinder_Rejected::detail)};

/// A terminated field path such as "az.pid.kp", naming a value in the wire `Config`.
using FieldPath = std::array<char, FIELD_PATH_SIZE>;

/// Overwrite `base` with the fields `changes` carries, then validate the whole result.
///
/// @param[in] base the configuration to change.
/// @param[in] changes the fields to change; fields not present keep `base`'s values.
///
/// @return the merged configuration, or the path of the first value that breaks a bound or
///         rule (see `validateConfig`).
[[nodiscard]] std::expected<Config_t, FieldPath> mergeConfig(const Config_t& base,
                                                             const starfinder_Config& changes);

/// Check every value against its hard bounds, then the cross-field rules.
///
/// Bounds are checked in the wire message's field order; NaN and ±infinity are outside
/// every bound. A broken rule is reported by the field the rule constrains.
///
/// @param[in] config the configuration.
///
/// @return nothing, or the path of the first value that breaks a bound or rule.
[[nodiscard]] std::expected<void, FieldPath> validateConfig(const Config_t& config);

/// The whole configuration on the wire.
///
/// @param[in] config the configuration.
///
/// @return the message, every field present.
[[nodiscard]] starfinder_Config toWire(const Config_t& config);

/// Whether `next` differs from `running` in a value that applies only at boot.
///
/// @param[in] running the configuration the telescope booted with.
/// @param[in] next the configuration to compare.
///
/// @return true if a reboot is needed for `next` to apply in full.
[[nodiscard]] bool needsReboot(const Config_t& running, const Config_t& next);

} // namespace core
