/// @file
/// Sends the telemetry message to the connected ground station.

#pragma once

#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/gps/gps.hpp"
#include "core/link/link_snapshot.hpp"
#include "core/ota/ota_session.hpp"
#include "core/telemetry/telemetry.hpp"
#include "proto/telemetry.pb.h"
#include "runtime/command_server.hpp"
#include "runtime/udp_sender.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace runtime
{

/// UDP port on the ground station that receives telemetry.
inline constexpr uint16_t TELEMETRY_PORT{8001};

/// Sends one telemetry datagram per period to the current command client, and nothing while
/// there is none.
///
/// Used by the task that runs the network loop, right after each pass. Not thread-safe; no
/// heap.
class TelemetryPublisher
{
public:
  /// Create a publisher. The server, telemetry, sender, and config store must outlive it.
  ///
  /// @param[in] server knows the command client's address.
  /// @param[in] telemetry paces and builds the messages.
  /// @param[in] sender the UDP socket, already open.
  /// @param[in] config the config store, on the same task; its snapshot goes in each message.
  /// @param[in] port the ground station's UDP port.
  TelemetryPublisher(const CommandServer& server, core::Telemetry& telemetry, UdpSender& sender,
                     const core::ConfigStore& config, uint16_t port = TELEMETRY_PORT);

  /// Whether to call `publish` now. With no client connected this is false and does not use up
  /// the period, so a new client gets its first message at once.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return true once per period while a client is connected.
  [[nodiscard]] bool due(uint64_t nowUs);

  /// Build a message and send it to the client.
  ///
  /// @param[in] control the control loop's latest snapshot, or none before its first tick, in
  ///            which case nothing is sent.
  /// @param[in] link the network loop's snapshot; the sender's bytes and drops are added to it.
  /// @param[in] gps the GPS fix, or none.
  /// @param[in] freeHeapBytes free heap, in bytes.
  /// @param[in] logLinesDropped log lines the forwarder lost so far.
  /// @param[in] ota the OTA session's snapshot.
  /// @param[in] camera the camera service's snapshot.
  void publish(const std::optional<core::ControlSnapshot_t>& control, core::LinkSnapshot_t link,
               const std::optional<core::GpsFix_t>& gps, uint32_t freeHeapBytes,
               uint32_t logLinesDropped, const core::OtaSnapshot_t& ota,
               const core::CameraSnapshot_t& camera);

private:
  const CommandServer& m_server;     ///< Knows the client's address.
  core::Telemetry& m_telemetry;      ///< Pacing and assembly.
  UdpSender& m_sender;               ///< UDP socket.
  const core::ConfigStore& m_config; ///< Source of the config snapshot.
  uint16_t m_port;                   ///< The ground station's UDP port.
  /// Encoded message; a member to keep it off the task's stack.
  std::array<std::byte, starfinder_Telemetry_size> m_datagram{};
};

} // namespace runtime
