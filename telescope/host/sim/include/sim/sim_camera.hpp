/// @file
/// The simulated camera sensor: generated frames served as JPEG.

#pragma once

#include "core/hw/camera_sensor.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace sim
{

/// A camera that renders a black frame with a bright disk at the centre and the frame counter
/// as a block pattern in the top-left corner, and serves it as a JPEG (quality 80).
///
/// The disk's level is `clamp(8 × exposureUs / 1000 × gain, 0, 255)` in manual mode and a fixed
/// mid value in auto mode. A capture finishes at once: `frameSize()` answers right after
/// `startCapture()`. Not thread-safe, as the interface's single camera task.
class SimCamera final : public core::CameraSensor
{
public:
  /// Disk level per millisecond of exposure at gain 1.
  static constexpr float LEVEL_PER_MS = 8.0F;
  /// Disk level in auto exposure.
  static constexpr uint8_t AUTO_LEVEL = 128;

  SimCamera() = default;
  ~SimCamera() = default;
  SimCamera(const SimCamera&) = delete;
  SimCamera& operator=(const SimCamera&) = delete;
  SimCamera(SimCamera&&) = delete;
  SimCamera& operator=(SimCamera&&) = delete;

  /// @copydoc core::CameraSensor::configure
  [[nodiscard]] bool configure(const core::CameraSettings_t& settings) override;

  /// @copydoc core::CameraSensor::limits
  [[nodiscard]] core::CameraLimits_t limits() const override;

  /// @copydoc core::CameraSensor::startCapture
  [[nodiscard]] bool startCapture(core::Resolution resolution) override;

  /// @copydoc core::CameraSensor::frameSize
  [[nodiscard]] std::optional<std::size_t> frameSize() override;

  /// @copydoc core::CameraSensor::read
  [[nodiscard]] std::size_t read(std::span<std::byte> out) override;

  /// @copydoc core::CameraSensor::fifoLimitBytes
  [[nodiscard]] std::size_t fifoLimitBytes() const override;

  /// @return the settings in effect, after clamping; for tests.
  [[nodiscard]] core::CameraSettings_t settings() const { return m_settings; }

  /// @return the disk's pixel value in the last rendered frame, before encoding; for tests.
  [[nodiscard]] uint8_t lastCentreLevel() const { return m_centreLevel; }

private:
  core::CameraSettings_t m_settings; ///< Applied settings, clamped.
  std::vector<uint8_t> m_pixels;     ///< Rendered grey frame, reused across captures.
  std::vector<std::byte> m_jpeg;     ///< Encoded frame, reused across captures.
  std::size_t m_readPos{};           ///< Next byte of `m_jpeg` to serve.
  bool m_hasFrame{};                 ///< A capture has been started.
  uint16_t m_frameCounter{};         ///< Frames captured so far, drawn into the frame.
  uint8_t m_centreLevel{};           ///< Disk level of the last frame.
};

} // namespace sim
