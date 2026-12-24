/// @file
/// ArduCAM camera module with an OV2640 sensor: frames from the ArduCAM's FIFO over SPI, the
/// sensor's registers over SCCB on the shared I2C bus.

#pragma once

#include "core/hw/camera_sensor.hpp"

#include <driver/i2c_master.h>
#include <driver/spi_master.h>
#include <esp_err.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace esp32
{

/// The OV2640's 7-bit SCCB (I2C) address.
inline constexpr uint16_t OV2640_ADDRESS{0x30};

/// Bytes the driver moves from the FIFO in one SPI transaction; also the SPI bus's largest
/// transfer.
inline constexpr std::size_t ARDUCAM_DMA_BYTES{4096};

/// The ArduCAM's SPI wiring.
struct ArducamPins_t
{
  int sck;  ///< Clock.
  int mosi; ///< Data to the ArduCAM.
  int miso; ///< Data from the ArduCAM; may be an input-only GPIO.
  int cs;   ///< Chip select, active low.
};

/// How the camera is wired and built.
struct ArducamConfig_t
{
  spi_host_device_t host;     ///< SPI peripheral, used by this camera alone.
  ArducamPins_t pins;         ///< SPI wiring.
  std::size_t fifoLimitBytes; ///< FIFO size; a frame of this length or more is refused.
  uint32_t sensorClockHz;     ///< Frequency of the clock the board feeds the sensor (XVCLK).
};

/// `core::CameraSensor` for an ArduCAM Mini 2MP (or 2MP Plus) with its OV2640.
///
/// @details
/// The sensor runs in JPEG mode in one of two sensor modes: SVGA timing scaled to 640 × 480
/// for `VGA_640x480`, and full UXGA timing for `UXGA_1600x1200`. `startCapture` writes the
/// mode's registers when the resolution changes, then strobes the ArduCAM's capture: it
/// stores the next whole frame in its FIFO. `frameSize` polls the capture-done flag once per
/// call; frames the sensor needs to settle after a mode or exposure change are discarded
/// there, by re-triggering, so a call never waits for one. `read` streams the frame out in
/// one SPI burst that stays open across calls, through a DMA buffer inside the driver, so no
/// frame is ever allocated.
///
/// Exposure is set in µs and converted to the sensor's line periods for the mode in use, so
/// the same µs gives the same brightness in both modes; `limits` reports the range both modes
/// can do (the SVGA mode's shorter frame bounds the maximum, the UXGA mode's longer line the
/// minimum).
///
/// Not thread-safe: `init` runs once at startup, then only the camera task calls the
/// driver. The I2C bus is shared with the IMU; the `i2c_master` driver serializes their
/// transfers. The SPI host is the camera's alone. The driver holds its DMA buffer, so give it
/// static storage in internal RAM.
class ArducamOv2640 final : public core::CameraSensor
{
public:
  /// Describe the camera; nothing touches the hardware until `init`.
  ///
  /// @param[in] config the wiring and build settings.
  /// @param[in] i2cBus the I2C master bus the sensor is on.
  ArducamOv2640(const ArducamConfig_t& config, i2c_master_bus_handle_t i2cBus);
  ArducamOv2640(const ArducamOv2640&) = delete;
  ArducamOv2640& operator=(const ArducamOv2640&) = delete;
  ArducamOv2640(ArducamOv2640&&) = delete;
  ArducamOv2640& operator=(ArducamOv2640&&) = delete;
  ~ArducamOv2640() = default;

  /// Start the SPI bus, check the ArduCAM answers, probe the sensor and check its ID, reset
  /// it, and configure JPEG output at 640 × 480 with auto exposure. Blocks for about 100 ms.
  /// Call once at startup; until it succeeds, every capture and configure fails.
  ///
  /// @return `ESP_OK`; `ESP_ERR_INVALID_RESPONSE` if the ArduCAM's test register does not
  ///         read back or the sensor ID is wrong (the log names what was read); or the SPI
  ///         or I2C driver's error.
  [[nodiscard]] esp_err_t init();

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

private:
  /// Where the current frame is.
  enum class Capture : uint8_t
  {
    NONE,      ///< No capture started, or the last one failed or was read out.
    CAPTURING, ///< Waiting for the capture-done flag.
    READY,     ///< Done; its bytes are being read.
  };

  /// Line periods of `exposureUs` in `resolution`'s sensor mode.
  ///
  /// @param[in] exposureUs the exposure, in µs.
  /// @param[in] resolution the mode.
  /// @return the line periods, at least 1, at most the mode's frame less one line.
  [[nodiscard]] uint32_t exposureLines(uint32_t exposureUs, core::Resolution resolution) const;

  /// Write AEC/AGC on, or AEC/AGC off with the manual exposure and gain, for the current mode.
  ///
  /// @return `ESP_OK`, or the I2C driver's error.
  [[nodiscard]] esp_err_t writeExposure();

  /// Write the registers of `resolution`'s mode, its window, clocks, JPEG output, and quality.
  ///
  /// @param[in] resolution the mode.
  /// @return `ESP_OK`, or the I2C driver's error.
  [[nodiscard]] esp_err_t writeMode(core::Resolution resolution);

  /// Write registers in order; a write to the bank select register switches banks.
  ///
  /// @param[in] table register and value pairs.
  /// @return `ESP_OK`, or the I2C driver's error at the first failing write.
  [[nodiscard]] esp_err_t writeTable(std::span<const std::array<uint8_t, 2>> table);

  /// Write one sensor register, selecting its bank first if needed.
  ///
  /// @param[in] bank the register bank (0 DSP, 1 sensor).
  /// @param[in] reg the register address.
  /// @param[in] value the value.
  /// @return `ESP_OK`, or the I2C driver's error.
  [[nodiscard]] esp_err_t writeSensor(uint8_t bank, uint8_t reg, uint8_t value);

  /// Read one sensor register, selecting its bank first if needed.
  ///
  /// @param[in] bank the register bank (0 DSP, 1 sensor).
  /// @param[in] reg the register address.
  /// @param[out] value the value read.
  /// @return `ESP_OK`, or the I2C driver's error.
  [[nodiscard]] esp_err_t readSensor(uint8_t bank, uint8_t reg, uint8_t& value);

  /// Write the bank select register.
  ///
  /// @param[in] bank the register bank (0 DSP, 1 sensor).
  /// @return `ESP_OK`, or the I2C driver's error.
  [[nodiscard]] esp_err_t selectBank(uint8_t bank);

  /// Write one ArduCAM register.
  ///
  /// @param[in] reg the register address (bit 7 clear).
  /// @param[in] value the value.
  /// @return `ESP_OK`, or the SPI driver's error.
  [[nodiscard]] esp_err_t writeChip(uint8_t reg, uint8_t value);

  /// Read one ArduCAM register.
  ///
  /// @param[in] reg the register address (bit 7 clear).
  /// @param[out] value the value read.
  /// @return `ESP_OK`, or the SPI driver's error.
  [[nodiscard]] esp_err_t readChip(uint8_t reg, uint8_t& value);

  /// Clear the FIFO and its done flag, and strobe a capture of the next frame.
  ///
  /// @return `ESP_OK`, or the SPI driver's error.
  [[nodiscard]] esp_err_t triggerCapture();

  /// Open the FIFO burst read: take the bus and send the burst command, keeping CS low.
  ///
  /// @return `ESP_OK`, or the SPI driver's error (the bus is then released).
  [[nodiscard]] esp_err_t beginBurst();

  /// Clock the next FIFO bytes into the DMA buffer; the last fill of the frame raises CS and
  /// releases the bus.
  ///
  /// @return `ESP_OK`, or the SPI driver's error (the burst is then ended).
  [[nodiscard]] esp_err_t fillBuffer();

  /// End an open burst, if any: one more byte without keeping CS low, then release the bus.
  void endBurst();

  ArducamConfig_t m_config;               ///< Wiring and build settings.
  i2c_master_bus_handle_t m_i2cBus;       ///< The shared I2C bus.
  i2c_master_dev_handle_t m_sensor{};     ///< The sensor, once `init` finds it.
  spi_device_handle_t m_spi{};            ///< The ArduCAM, once `init` adds it.
  bool m_ready{};                         ///< `init` succeeded.
  std::optional<uint8_t> m_bank;          ///< Selected register bank; none if unknown.
  std::optional<core::Resolution> m_mode; ///< Sensor mode written; none if unknown.
  core::CameraSettings_t m_settings;      ///< Exposure and gain in effect.
  uint8_t m_settleFrames{};               ///< Frames still to discard before one is kept.
  Capture m_capture{Capture::NONE};       ///< The current frame's state.
  std::size_t m_frameBytes{};             ///< The current frame's length, once known.
  std::size_t m_remaining{};              ///< Frame bytes not yet handed to `read`.
  std::size_t m_unclocked{};              ///< FIFO bytes not yet clocked out of the burst.
  bool m_burst{};                         ///< A burst is open: CS low, bus held.
  bool m_firstFill{};                     ///< The next fill is the burst's first.
  std::size_t m_dmaBegin{};               ///< Next unread byte in `m_dma`.
  std::size_t m_dmaEnd{};                 ///< End of the valid bytes in `m_dma`.
  alignas(4) std::array<uint8_t, ARDUCAM_DMA_BYTES> m_dma{}; ///< SPI receive buffer.
};

} // namespace esp32
