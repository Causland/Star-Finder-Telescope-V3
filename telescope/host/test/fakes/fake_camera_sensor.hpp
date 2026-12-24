/// @file
/// Shared test fake for core::CameraSensor.

#pragma once

#include "core/hw/camera_sensor.hpp"

#include <algorithm>
#include <cstddef>
#include <optional>
#include <span>

namespace test
{

/// A sensor whose frames are runs of a fixed byte, sized by the test.
///
/// `startCapture()` records the resolution; the frame size is then reported at once, or
/// never with `neverFinish`. `read()` hands out the frame in order and returns 0 once
/// `failAfterBytes` bytes have been read.
class FakeCameraSensor final : public core::CameraSensor
{
public:
  [[nodiscard]] bool configure(const core::CameraSettings_t& settings) override
  {
    lastSettings = settings;
    ++configureCalls;
    return !failConfigure;
  }

  [[nodiscard]] core::CameraLimits_t limits() const override { return cameraLimits; }

  [[nodiscard]] bool startCapture(core::Resolution resolution) override
  {
    lastResolution = resolution;
    ++startCalls;
    m_readSoFar = 0;
    return !failStart;
  }

  [[nodiscard]] std::optional<std::size_t> frameSize() override
  {
    if (neverFinish)
    {
      return std::nullopt;
    }
    return currentFrameBytes();
  }

  [[nodiscard]] std::size_t read(std::span<std::byte> out) override
  {
    std::size_t available = currentFrameBytes() - std::min(m_readSoFar, currentFrameBytes());
    if (failAfterBytes.has_value())
    {
      available = std::min(available, *failAfterBytes - std::min(m_readSoFar, *failAfterBytes));
    }
    const std::size_t count = std::min(out.size(), available);
    std::fill_n(out.begin(), count, fillByte);
    m_readSoFar += count;
    bytesRead += count;
    return count;
  }

  [[nodiscard]] std::size_t fifoLimitBytes() const override { return fifoLimit; }

  std::size_t vgaBytes{2000};                ///< Frame size for `VGA_640x480`.
  std::size_t uxgaBytes{50000};              ///< Frame size for `UXGA_1600x1200`.
  bool failConfigure{false};                 ///< `configure()` returns false.
  bool failStart{false};                     ///< `startCapture()` returns false.
  bool neverFinish{false};                   ///< `frameSize()` stays `nullopt`.
  std::optional<std::size_t> failAfterBytes; ///< `read()` returns 0 after this many bytes.
  std::byte fillByte{0xAB};                  ///< Value of every frame byte.
  std::size_t fifoLimit{0x60000};            ///< Value `fifoLimitBytes()` returns.
  core::CameraLimits_t cameraLimits{.exposureMinUs = 100,
                                    .exposureMaxUs = 66000,
                                    .gainMax = 32.0F}; ///< Value `limits()` returns.

  core::CameraSettings_t lastSettings{};          ///< Settings of the last `configure()`.
  std::optional<core::Resolution> lastResolution; ///< Resolution of the last `startCapture()`.
  int configureCalls{0};                          ///< Number of `configure()` calls.
  int startCalls{0};                              ///< Number of `startCapture()` calls.
  std::size_t bytesRead{0};                       ///< Frame bytes handed out by `read()`, ever.

private:
  [[nodiscard]] std::size_t currentFrameBytes() const
  {
    return lastResolution == core::Resolution::UXGA_1600x1200 ? uxgaBytes : vgaBytes;
  }

  std::size_t m_readSoFar{0};
};

} // namespace test
