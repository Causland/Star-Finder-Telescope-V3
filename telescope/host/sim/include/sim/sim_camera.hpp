/// @file
/// The simulated camera sensor: generated frames served as JPEG.

#pragma once

#include "core/hw/camera_sensor.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <random>
#include <span>
#include <vector>

namespace sim
{

/// How the simulated picture depends on the focus knob, and its noise.
struct CameraParams_t
{
  double bestFocusDeg{}; ///< Focus axis angle of the sharpest picture, in degrees.
  /// Radius of the blur for each degree away from the best focus, in live-view pixels; a
  /// photo's blur covers the same part of the picture. 0 is always sharp. Not below 0.
  double blurPxPerDeg{};
  /// Largest error added to each pixel, in levels, uniform either way. 0 is none. Not below 0.
  double noiseLevels{};
  uint32_t seed{1}; ///< Seed of the noise.
};

/// A camera that renders a black frame with a bright disk at the centre and the frame counter
/// as a block pattern in the top-left corner, and serves it as a JPEG (quality 80).
///
/// Away from the best focus the disk is blurred as a telescope's picture is: every point of it
/// becomes a circle that grows with the distance, and the light in the picture stays the same.
/// The frame counter stays sharp.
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

  /// A camera that is always in focus.
  SimCamera() = default;

  /// A camera that is in focus at one angle of the focus axis.
  ///
  /// @param[in] params the blur and the noise.
  /// @param[in] focusDeg reads the focus axis's true angle, in degrees; called by
  ///                     `startCapture`, on its thread.
  SimCamera(const CameraParams_t& params, std::function<double()> focusDeg);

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

  /// @return the last rendered frame before encoding, row by row; for tests.
  [[nodiscard]] std::span<const uint8_t> pixels() const { return m_pixels; }

  /// @return the disk's level in the last rendered frame, before blur and noise; for tests.
  [[nodiscard]] uint8_t lastCentreLevel() const { return m_centreLevel; }

private:
  /// Draw the disk.
  ///
  /// @param[in] width the frame's width, in pixels.
  /// @param[in] height the frame's height, in pixels.
  void drawDisk(int width, int height);

  /// Add the noise to every pixel.
  void addNoise();

  CameraParams_t m_params;            ///< The blur and the noise.
  std::function<double()> m_focusDeg; ///< Reads the focus axis's true angle; may be empty.
  std::minstd_rand m_noise;           ///< The noise's generator.
  core::CameraSettings_t m_settings;  ///< Applied settings, clamped.
  std::vector<uint8_t> m_pixels;      ///< Rendered grey frame, reused across captures.
  std::vector<std::byte> m_jpeg;      ///< Encoded frame, reused across captures.
  std::size_t m_readPos{};            ///< Next byte of `m_jpeg` to serve.
  bool m_hasFrame{};                  ///< A capture has been started.
  uint16_t m_frameCounter{};          ///< Frames captured so far, drawn into the frame.
  uint8_t m_centreLevel{};            ///< Disk level of the last frame.
};

} // namespace sim
