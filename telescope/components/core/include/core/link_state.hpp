/// @file
/// State of the link to the ground station, as published by the link monitor.

#pragma once

#include <cstdint>

namespace core
{

/// Whether the ground station is reachable (docs/architecture/core/link.md).
enum class LinkState : uint8_t
{
  CONNECTED,    ///< A command client is connected and active.
  SILENT,       ///< Connected, but no command or OTA data for longer than the timeout.
  DISCONNECTED, ///< No command client.
};

} // namespace core
