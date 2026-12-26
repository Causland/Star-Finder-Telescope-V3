/// @file
/// Hardware interface for the lens-mounted camera sensor (OV2640 behind an ArduCAM FIFO).

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace core
{

/// Frame size of one capture.
// NOLINTBEGIN(readability-identifier-naming): the names state the pixel dimensions.
enum class Resolution : uint8_t
{
  VGA_640x480,    ///< Live-view preview.
  UXGA_1600x1200, ///< Full-resolution photo.
};
// NOLINTEND(readability-identifier-naming)

/// Exposure and gain to apply.
struct CameraSettings_t
{
  bool autoExposure{true}; ///< The sensor sets exposure and gain itself.
  uint32_t exposureUs{};   ///< Manual exposure time in µs; ignored with `autoExposure`.
  float gain{1.0F};        ///< Manual gain multiplier, at least 1; ignored with `autoExposure`.
};

/// Range of the manual exposure and gain the sensor accepts.
struct CameraLimits_t
{
  uint32_t exposureMinUs{}; ///< Shortest manual exposure, in µs.
  uint32_t exposureMaxUs{}; ///< Longest manual exposure, in µs.
  float gainMax{};          ///< Largest manual gain multiplier.
};

/// One camera sensor that captures JPEG frames into a hardware FIFO.
///
/// Implementations are drivers only: they perform bus transfers, which may block, so
/// only the camera task calls them, never the control tick. A capture is started, polled
/// until its size is known, then read out in bounded pieces; a whole frame is never
/// buffered by the caller. What to do with a failed or oversized frame belongs to the
/// camera service.
class CameraSensor
{
public:
  CameraSensor() = default;
  CameraSensor(const CameraSensor&) = delete;
  CameraSensor& operator=(const CameraSensor&) = delete;
  CameraSensor(CameraSensor&&) = delete;
  CameraSensor& operator=(CameraSensor&&) = delete;

  /// Apply exposure and gain, clamping manual values to `limits()`.
  ///
  /// @param[in] settings the exposure and gain to apply.
  ///
  /// @return false if the sensor could not be configured.
  [[nodiscard]] virtual bool configure(const CameraSettings_t& settings) = 0;

  /// Get the range of manual exposure and gain.
  [[nodiscard]] virtual CameraLimits_t limits() const = 0;

  /// Begin capturing one frame at `resolution`.
  ///
  /// @param[in] resolution the frame's resolution.
  ///
  /// @return false if the capture could not be started.
  [[nodiscard]] virtual bool startCapture(Resolution resolution) = 0;

  /// Poll the capture started by `startCapture()`.
  ///
  /// @return `std::nullopt` while the capture is not done, 0 if it failed, otherwise the
  ///         frame's size in bytes.
  [[nodiscard]] virtual std::optional<std::size_t> frameSize() = 0;

  /// Read the next bytes of the captured frame into `out`.
  ///
  /// @param[out] out the buffer to fill from its start.
  ///
  /// @return the number of bytes written to `out`; 0 once the frame is read out or the
  ///         read failed.
  [[nodiscard]] virtual std::size_t read(std::span<std::byte> out) = 0;

  /// Get the largest frame the FIFO can hold; a reported size of 0 or at least this fails.
  [[nodiscard]] virtual std::size_t fifoLimitBytes() const = 0;

protected:
  ~CameraSensor() = default;
};

} // namespace core
