/// @file
/// Link monitor: turns connection events and command activity into `LinkState`.

#pragma once

#include "core/link_state.hpp"

#include <cstdint>

namespace core
{

/// What happened on the command link during one network pass.
struct LinkEvents_t
{
  bool disconnected{};    ///< The command client went away (applied first).
  bool connected{};       ///< A command client connected (applied second).
  bool commandReceived{}; ///< A request arrived or was refused (applied last).
};

/// Tracks whether the ground station is connected, silent, or gone.
///
/// A connection counts as activity, so a fresh client is `CONNECTED` until the timeout.
class LinkMonitor
{
public:
  /// @param[in] silenceTimeoutUs how long without activity before the link is `SILENT`.
  explicit LinkMonitor(uint64_t silenceTimeoutUs);

  /// Applies one pass's events and returns the resulting state.
  ///
  /// @param[in] nowUs current time in microseconds.
  /// @param[in] events what happened this pass.
  /// @return the link state to publish.
  [[nodiscard]] LinkState step(uint64_t nowUs, const LinkEvents_t& events);

  /// @return how many connections have been accepted so far.
  [[nodiscard]] uint32_t connections() const;

private:
  uint64_t m_silenceTimeoutUs; ///< Silence allowed before `SILENT`.
  bool m_connected{};          ///< Whether a client is connected.
  uint64_t m_lastActivityUs{}; ///< Time of the last connect or command.
  uint32_t m_connections{};    ///< Connections accepted so far.
};

} // namespace core
