/// @file
/// Shared test fake for core::CameraLink.

#pragma once

#include "core/camera/camera_service.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace test
{

/// A link that records every live-view datagram and every capture byte sent.
///
/// The capture connection is up while `connected` is set. `sendCapture()` takes at most
/// `maxTakePerCall` bytes per call (0: it would block), and reports the connection lost once
/// more than `failCaptureAfterBytes` bytes in all would have been sent.
class FakeCameraLink final : public core::CameraLink
{
public:
  void sendLiveView(std::span<const uint8_t> datagram) override
  {
    datagrams.emplace_back(datagram.begin(), datagram.end());
  }

  [[nodiscard]] bool captureListening(uint32_t captureId) override
  {
    lastListenId = captureId;
    ++listenCalls;
    return !failListen;
  }

  [[nodiscard]] bool captureConnected() override { return connected; }

  [[nodiscard]] std::optional<std::size_t> sendCapture(std::span<const std::byte> bytes) override
  {
    ++sendCalls;
    if (failCaptureAfterBytes.has_value() &&
        captureBytes.size() + bytes.size() > *failCaptureAfterBytes)
    {
      return std::nullopt;
    }
    const std::size_t taken{std::min(bytes.size(), maxTakePerCall.value_or(bytes.size()))};
    captureBytes.insert(captureBytes.end(), bytes.begin(),
                        bytes.begin() + static_cast<std::ptrdiff_t>(taken));
    return taken;
  }

  void closeCapture() override { ++closeCalls; }

  void refuseCaptureClients() override { ++refuseCalls; }

  bool connected{true};                             ///< `captureConnected()` returns this.
  bool failListen{false};                           ///< `captureListening()` returns false.
  std::optional<std::size_t> failCaptureAfterBytes; ///< `sendCapture()` fails past this total.
  std::optional<std::size_t> maxTakePerCall;        ///< Most bytes one `sendCapture()` takes.

  std::vector<std::vector<uint8_t>> datagrams; ///< Every live-view datagram, in order.
  std::vector<std::byte> captureBytes;         ///< Every capture byte sent, in order.
  std::optional<uint32_t> lastListenId;        ///< Capture ID of the last `captureListening()`.
  int listenCalls{0};                          ///< Number of `captureListening()` calls.
  int closeCalls{0};                           ///< Number of `closeCapture()` calls.
  int refuseCalls{0};                          ///< Number of `refuseCaptureClients()` calls.
  int sendCalls{0};                            ///< Number of `sendCapture()` calls.
};

} // namespace test
