/// @file
/// The link's published state and counters.

#pragma once

#include "core/link_state.hpp"

#include <cstdint>

namespace core
{

/// The link's state and counters after the latest network pass.
struct LinkSnapshot_t
{
  LinkState state{LinkState::DISCONNECTED}; ///< Link state from the monitor.
  uint32_t connections{};                   ///< Connections accepted so far.
  uint64_t bytesIn{};                       ///< Total bytes received.
  uint64_t bytesOut{};                      ///< Total bytes sent.
  uint32_t udpDrops{};                      ///< Datagrams that could not be sent.
};

} // namespace core
