/// @file
/// Socket shell of the camera: the capture TCP channel and the live-view datagrams.

#pragma once

#include "core/camera/camera_service.hpp"
#include "runtime/udp_sender.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace runtime
{

/// Default TCP port of the capture channel.
inline constexpr uint16_t CAPTURE_PORT{8006};

/// UDP port on the ground station that receives live view.
inline constexpr uint16_t LIVE_VIEW_PORT{8005};

/// The camera service's link: one capture client at a time over TCP, live view over UDP.
///
/// @details
/// The listening socket stays open from `listen` on. `captureListening` arms the server for one
/// photo and `closeCapture` disarms it. While armed, `captureConnected` accepts one client;
/// a client that connected before the server was armed is accepted too, since the ground
/// station connects as soon as it has the capture reply, which can be before the camera task's
/// next step arms the server. Any other connection is accepted and closed at once: a second
/// client while one is held, one pending between photos (`refuseCaptureClients`), and any
/// pending when a photo ends (no later photo can have been replied to yet, since the dispatcher
/// refuses `Capture` while one is in progress and the photo ends inside a step).
///
/// Live-view datagrams go to the command client's address, set by the network task with
/// `setLiveViewAddress`, at the port given at construction; nothing is sent while there is no
/// address or the port is 0.
///
/// All sockets are non-blocking and close-on-exec. The `CameraLink` calls, and the sender, are
/// used only from the camera task; `setLiveViewAddress` may be called from any thread.
class CaptureServer final : public core::CameraLink
{
public:
  /// @param[in] sender the live-view UDP socket, already open, used only by this server; must
  ///                   outlive it.
  /// @param[in] liveViewPort the ground station's live-view UDP port; 0 turns live view off.
  explicit CaptureServer(UdpSender& sender, uint16_t liveViewPort = LIVE_VIEW_PORT);
  CaptureServer(const CaptureServer&) = delete;
  CaptureServer& operator=(const CaptureServer&) = delete;
  CaptureServer(CaptureServer&&) = delete;
  CaptureServer& operator=(CaptureServer&&) = delete;
  /// Closes the client and the listener.
  ~CaptureServer();

  /// Opens the listening socket on all IPv4 interfaces.
  ///
  /// @param[in] port TCP port; 0 picks a free one (see `port()`).
  /// @return nothing, or the `errno` of the failing call.
  [[nodiscard]] std::expected<void, int> listen(uint16_t port);

  /// Get the bound port.
  ///
  /// @return the bound port (0 before `listen`).
  [[nodiscard]] uint16_t port() const;

  /// Set where live view goes: the command client's address, or none while no client is
  /// connected. Callable from any thread.
  ///
  /// @param[in] address IPv4 address, in host byte order, or none.
  void setLiveViewAddress(std::optional<uint32_t> address);

  /// Send one datagram to the live-view address and port, best effort; nothing without either.
  ///
  /// @param[in] datagram the encoded datagram.
  void sendLiveView(std::span<const uint8_t> datagram) override;

  /// Arm the server for one photo, dropping any client still held.
  ///
  /// @param[in] captureId the photo's ID; not used.
  ///
  /// @return false before `listen`.
  [[nodiscard]] bool captureListening(uint32_t captureId) override;

  /// While armed, accept a pending client and refuse any further one.
  ///
  /// @return whether a client is held.
  [[nodiscard]] bool captureConnected() override;

  /// Write what the client's socket takes of `bytes` now, without waiting.
  ///
  /// @param[in] bytes the next bytes of the stream.
  ///
  /// @return the bytes taken (0 when the socket buffer is full); none, with the client closed,
  ///         if it hung up or failed, or if no client is held.
  [[nodiscard]] std::optional<std::size_t> sendCapture(std::span<const std::byte> bytes) override;

  /// Close the client, disarm, and refuse any pending connection.
  void closeCapture() override;

  /// Accept every pending connection and close it; nothing before `listen`.
  void refuseCaptureClients() override;

private:
  /// Close the client, if any.
  void closeClient();

  UdpSender& m_sender;                        ///< Live-view socket.
  uint16_t m_liveViewPort;                    ///< Ground station's live-view port; 0 is off.
  std::atomic<uint32_t> m_liveViewAddress{0}; ///< Command client's IPv4, host order; 0 is none.
  int m_listenFd{-1};                         ///< Listening socket, or -1.
  int m_clientFd{-1};                         ///< Capture client socket, or -1.
  uint16_t m_port{};                          ///< Bound port.
  bool m_armed{false};                        ///< A photo is waiting for its client.
};

} // namespace runtime
