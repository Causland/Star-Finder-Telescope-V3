/// @file
/// The network loop: command frames in, dispatcher, responses out, and the link state.

#pragma once

#include "core/control/control_loop.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/link/framing.hpp"
#include "core/link/link_monitor.hpp"
#include "core/link_state.hpp"
#include "proto/command.pb.h"
#include "runtime/command_server.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace runtime
{

/// How long the command link may stay quiet before it is `SILENT`, in µs.
inline constexpr uint64_t LINK_SILENCE_TIMEOUT_US{3'000'000};

/// Most request frames one `step` takes. Bounds a pass so the task gets back to waiting and
/// steps the link monitor even while a client keeps sending; the rest wait for the next pass.
inline constexpr std::size_t MAX_FRAMES_PER_PASS{8};

/// The link's state and counters after the latest pass.
struct LinkSnapshot_t
{
  core::LinkState state{core::LinkState::DISCONNECTED}; ///< Link state from the monitor.
  uint32_t connections{};                               ///< Connections accepted so far.
  uint64_t bytesIn{};                                   ///< Total bytes received.
  uint64_t bytesOut{};                                  ///< Total bytes sent.
};

/// Moves command requests from the socket shell to the dispatcher and responses back
/// (docs/architecture/core/link.md).
///
/// The caller runs `step` repeatedly on one task, submits each returned intent to the
/// control loop, passes the control loop's results to the next `step`, and calls `busy`
/// when the intent could not be submitted. One request is in flight at a time: while it
/// is, no further frames are read, so TCP back-pressures the client. Every connection must
/// start with `Hello`. Not thread-safe; no heap.
class NetworkLoop
{
public:
  /// Create a loop with no connection.
  ///
  /// @param[in] server the socket shell, already listening; must outlive the loop.
  /// @param[in] dispatcher the dispatcher; must outlive the loop and be used only by it.
  NetworkLoop(CommandServer& server, core::CommandDispatcher& dispatcher);

  /// Run one pass: answer finished requests, accept a connection, send output, read
  /// frames until one becomes an intent, and update the link state.
  ///
  /// A frame or decode error closes the connection. A response for a connection that has
  /// since closed or been replaced is dropped.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] results the control loop's results since the last pass; results with tags
  ///            not in flight are ignored.
  ///
  /// @return the intent to submit to the control loop, or none.
  [[nodiscard]] std::optional<core::Intent_t> step(uint64_t nowUs,
                                                   std::span<const core::IntentResult_t> results);

  /// Refuse the intent the last `step` returned because the control loop's queue was full.
  ///
  /// Precondition: that intent is still in flight.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void busy(uint64_t nowUs);

  /// The link state and counters after the latest pass.
  ///
  /// @return the snapshot.
  [[nodiscard]] LinkSnapshot_t snapshot() const;

private:
  /// What one pass's frame reading produced.
  struct FramesRead_t
  {
    std::optional<core::Intent_t> intent; ///< The intent of a queued request, or none.
    bool commandReceived{};               ///< A request arrived or was refused.
  };

  /// Read and handle up to `MAX_FRAMES_PER_PASS` frames while the client is connected, idle,
  /// and nothing is in flight.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return the intent, if any, and whether a request arrived.
  FramesRead_t readFrames(uint64_t nowUs);

  /// Encode a response and start sending it to the current client.
  ///
  /// @param[in] response the response.
  void send(const starfinder_Response& response);

  CommandServer& m_server;                                   ///< Socket shell.
  core::CommandDispatcher& m_dispatcher;                     ///< Request handling.
  core::LinkMonitor m_monitor{LINK_SILENCE_TIMEOUT_US};      ///< Link state.
  core::RequestDecoder m_decoder;                            ///< Current connection's frames.
  std::array<std::byte, core::MAX_RESPONSE_FRAME> m_frame{}; ///< Encoded response.
  uint32_t m_connection{};         ///< Id of the current connection; increments on accept.
  uint32_t m_inFlightConnection{}; ///< Connection that sent the in-flight request.
  bool m_helloReceived{};          ///< The current connection has sent `Hello`.
  bool m_linkUp{};                 ///< The monitor was last told a client is connected.
  core::LinkState m_state{core::LinkState::DISCONNECTED}; ///< State from the last pass.
};

} // namespace runtime
