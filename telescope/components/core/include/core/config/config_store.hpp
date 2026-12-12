/// @file
/// The config store: the effective configuration, staged changes, and loading and saving it.

#pragma once

#include "core/config/config.hpp"
#include "core/hw/settings_store.hpp"
#include "proto/config.pb.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>

namespace core
{

/// Where the configuration the telescope booted with came from.
enum class ConfigSource : uint8_t
{
  STORED,         ///< The stored config, with defaults for the fields it lacks.
  NOTHING_STORED, ///< Defaults: nothing stored, or it could not be read.
  UNREADABLE,     ///< Defaults: the stored blob does not decode.
  INVALID,        ///< Defaults: a stored value breaks a bound or rule (`invalidField()`).
};

/// The name of a config source, for the boot log.
///
/// @param[in] source the source.
///
/// @return its enumerator's name, such as "NOTHING_STORED".
[[nodiscard]] const char* sourceName(ConfigSource source);

/// What telemetry reports about the configuration.
struct ConfigSnapshot_t
{
  ConfigSource source{ConfigSource::NOTHING_STORED}; ///< Source of the boot config.
  bool unsaved{}; ///< A change has been applied since boot or the last successful save.
};

/// Owns the effective configuration, a change staged until the control tick applies it, and
/// the configuration loaded at boot (docs/architecture/core/config-store.md).
///
/// Changes are staged, then committed once the tick has applied them, or discarded, so the
/// store never claims a configuration the tick did not apply. It decides nothing about when
/// saving is safe: the supervisor gates `ConfigSave`. Not thread-safe; after construction it
/// belongs to the network task.
class ConfigStore
{
public:
  /// Load the stored config, falling back to the defaults if nothing valid is stored.
  ///
  /// @param[in] defaults the composition root's defaults; must be valid (asserted).
  /// @param[in] settings the storage; must outlive the store.
  ConfigStore(const Config_t& defaults, SettingsStore& settings);

  /// The effective configuration, including values that apply only at the next boot.
  ///
  /// @return the configuration.
  [[nodiscard]] const Config_t& current() const;

  /// The stored value that made the boot fall back to defaults.
  ///
  /// @return its field path when the source is `INVALID`, otherwise none.
  [[nodiscard]] const std::optional<FieldPath>& invalidField() const;

  /// Merge a change onto the current configuration and stage the result, replacing any staged
  /// one. On a rejection nothing is staged.
  ///
  /// @param[in] changes the fields to change.
  ///
  /// @return the staged configuration, or the path of the first value it breaks.
  [[nodiscard]] std::expected<Config_t, FieldPath> stage(const starfinder_Config& changes);

  /// Stage the defaults, replacing any staged configuration.
  ///
  /// @return the staged configuration.
  const Config_t& stageDefaults();

  /// Make the staged configuration current, unsaved. Precondition: one is staged (asserted).
  ///
  /// @return true if the current configuration differs from the one loaded at boot in a value
  ///         that applies only at boot.
  [[nodiscard]] bool commit();

  /// Drop the staged configuration, if any.
  void discard();

  /// Write the current configuration to storage; on success it is no longer unsaved.
  ///
  /// @return nothing, or the platform error code.
  [[nodiscard]] std::expected<void, int> save();

  /// The boot source and whether changes are unsaved.
  ///
  /// @return the snapshot.
  [[nodiscard]] ConfigSnapshot_t snapshot() const;

private:
  /// Load and validate the stored configuration; sets the source and invalid field.
  ///
  /// @return the configuration to boot with: the stored one, or the defaults.
  Config_t load();

  Config_t m_defaults;                     ///< The composition root's defaults.
  SettingsStore& m_settings;               ///< Storage.
  ConfigSource m_source{};                 ///< Source of the boot config; set by `load`.
  std::optional<FieldPath> m_invalidField; ///< Field that made the boot use defaults.
  /// Encoded blob, for loading and saving without a stack buffer.
  std::array<pb_byte_t, starfinder_Config_size> m_blob{};
  Config_t m_boot;                  ///< The configuration loaded at boot.
  Config_t m_current;               ///< The effective configuration.
  std::optional<Config_t> m_staged; ///< Waiting for the tick's result.
  bool m_unsaved{};                 ///< Changed since boot or the last successful save.
};

} // namespace core
