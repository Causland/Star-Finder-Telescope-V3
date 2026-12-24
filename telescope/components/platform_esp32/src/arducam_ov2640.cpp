/// @file
/// ArduCAM camera module with an OV2640 sensor, over the ESP-IDF SPI and I2C master drivers.

#include "esp32/arducam_ov2640.hpp"

#include "ov2640_regs.hpp"

#include <esp_check.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <algorithm>
#include <cmath>

namespace esp32
{

namespace
{

/// Log tag for this driver.
constexpr const char* TAG{"arducam"};

/// SPI clock: the ArduCAM's maximum (hardware application note, section 4).
constexpr int SPI_CLOCK_HZ{8'000'000};

/// SPI mode: CPOL 0, CPHA 0, as the ArduCAM is driven in practice. The application note
/// says "mode 0 with POL = 0 and PHA = 1", which contradicts itself; checked on the bench.
constexpr uint8_t SPI_MODE{0};

/// SCCB clock for the sensor, in Hz: the standard rate, below the bus's 400 kHz devices.
constexpr uint32_t SCCB_SPEED_HZ{100'000};

/// Timeout for the startup probe, in ms.
constexpr int PROBE_TIMEOUT_MS{50};

/// Timeout for each SCCB transfer, in ms: covers waiting behind an IMU transfer.
constexpr int SCCB_TIMEOUT_MS{20};

/// Delay after the sensor reset before it takes registers, in ms.
constexpr uint32_t RESET_DELAY_MS{10};

/// Delay after a mode's registers before the JPEG registers, in ms (as esp32-camera).
constexpr uint32_t MODE_DELAY_MS{10};

/// Frames discarded after a mode change: the first frames carry the old timing and exposure.
constexpr uint8_t MODE_SETTLE_FRAMES{2};

/// Frames discarded after an exposure or gain change: the frame being exposed when the
/// registers change is a mix.
constexpr uint8_t CONFIGURE_SETTLE_FRAMES{1};

// ArduCAM registers (ArduCAM-M-2MP hardware application note, table 1). Bit 7 of the command
// byte selects a write.
constexpr uint8_t CHIP_WRITE{0x80};       ///< Command bit for a register write.
constexpr uint8_t CHIP_TEST{0x00};        ///< Test register: reads back what was written.
constexpr uint8_t CHIP_CAPTURE{0x01};     ///< Bit[2:0]: frames per capture, less one.
constexpr uint8_t CHIP_FIFO{0x04};        ///< FIFO control strobes.
constexpr uint8_t CHIP_BURST{0x3C};       ///< Burst FIFO read.
constexpr uint8_t CHIP_VERSION{0x40};     ///< ArduChip version.
constexpr uint8_t CHIP_STATUS{0x41};      ///< Bit[3]: capture done.
constexpr uint8_t CHIP_SIZE_LOW{0x42};    ///< FIFO length bits [7:0].
constexpr uint8_t CHIP_SIZE_MID{0x43};    ///< FIFO length bits [15:8].
constexpr uint8_t CHIP_SIZE_HIGH{0x44};   ///< FIFO length bits [18:16]; more on the Plus.
constexpr uint8_t TEST_PATTERN{0x55};     ///< Value written to the test register.
constexpr uint8_t ONE_FRAME{0x00};        ///< `CHIP_CAPTURE` value for one frame.
constexpr uint8_t FIFO_CLEAR_DONE{0x01};  ///< `CHIP_FIFO`: clear the capture-done flag.
constexpr uint8_t FIFO_START{0x02};       ///< `CHIP_FIFO`: start a capture.
constexpr uint8_t FIFO_RESET_WRITE{0x10}; ///< `CHIP_FIFO`: reset the write pointer.
constexpr uint8_t FIFO_RESET_READ{0x20};  ///< `CHIP_FIFO`: reset the read pointer.
constexpr uint8_t STATUS_DONE{0x08};      ///< `CHIP_STATUS`: the capture is in the FIFO.

/// FIFO length high bits on the Mini 2MP (a 19-bit length, up to 512 KiB).
constexpr uint8_t SIZE_HIGH_MASK_MINI{0x07};
/// FIFO length high bits on the Plus boards (a 23-bit length, up to 8 MiB).
constexpr uint8_t SIZE_HIGH_MASK_PLUS{0x7F};
/// Largest FIFO limit the Mini's 19-bit length covers.
constexpr std::size_t MINI_LENGTH_SPAN{std::size_t{1} << 19U};

/// JPEG start-of-image marker bytes.
constexpr uint8_t JPEG_MARKER{0xFF};
constexpr uint8_t JPEG_SOI{0xD8}; ///< See `JPEG_MARKER`.

/// DMA receive length unit on the ESP32: buffers and lengths in multiples of 4 bytes reach
/// the driver without a bounce buffer, which would be a heap allocation per transfer.
constexpr std::size_t DMA_ALIGN{4};

constexpr uint32_t US_PER_S{1'000'000};

/// The largest gain the GAIN register reaches: four doublings times (1 + 15/16).
constexpr float GAIN_MAX{16.0F * (1.0F + (15.0F / 16.0F))};

/// Doubling stages in the GAIN register (bits 4 to 7).
constexpr int GAIN_DOUBLINGS{4};

/// @param[in] resolution a capture resolution.
/// @return the sensor mode's line period, in sensor clocks.
constexpr uint32_t lineClocks(core::Resolution resolution)
{
  return resolution == core::Resolution::UXGA_1600x1200 ? ov2640::UXGA_LINE_CLOCKS
                                                        : ov2640::SVGA_LINE_CLOCKS;
}

/// @param[in] resolution a capture resolution.
/// @return the sensor mode's longest exposure, in lines: one frame less one line.
constexpr uint32_t maxLines(core::Resolution resolution)
{
  return (resolution == core::Resolution::UXGA_1600x1200 ? ov2640::UXGA_FRAME_LINES
                                                         : ov2640::SVGA_FRAME_LINES) -
         1;
}

/// Encode a gain multiplier for the GAIN register: up to four doublings (bits 4 to 7, set
/// from bit 4 up), then a fine factor 1 + n/16 (bits 0 to 3).
///
/// @param[in] gain the multiplier, 1 to `GAIN_MAX`.
/// @return the register value.
uint8_t gainRegister(float gain)
{
  float rest{std::clamp(gain, 1.0F, GAIN_MAX)};
  int doublings{};
  while (doublings < GAIN_DOUBLINGS && rest >= 2.0F)
  {
    rest /= 2.0F;
    ++doublings;
  }
  long fine{std::lround((rest - 1.0F) * 16.0F)};
  if (fine >= 16 && doublings < GAIN_DOUBLINGS)
  {
    ++doublings; // rounded up to the next doubling
    fine = 0;
  }
  fine = std::clamp(fine, 0L, 15L);
  const auto doublingBits{
      static_cast<uint8_t>(((1U << static_cast<unsigned>(doublings)) - 1U) << 4U)};
  return static_cast<uint8_t>(doublingBits | static_cast<uint8_t>(fine));
}

/// @param[in] value a byte count.
/// @return `value` rounded up to a multiple of `DMA_ALIGN`.
constexpr std::size_t roundUpDma(std::size_t value)
{
  return (value + DMA_ALIGN - 1) / DMA_ALIGN * DMA_ALIGN;
}

} // namespace

ArducamOv2640::ArducamOv2640(const ArducamConfig_t& config, i2c_master_bus_handle_t i2cBus)
    : m_config{config}, m_i2cBus{i2cBus}
{
  m_config.sensorClockHz = std::max<uint32_t>(m_config.sensorClockHz, 1);
}

// NOLINTBEGIN(misc-const-correctness): ESP_RETURN_ON_ERROR declares a non-const local.
esp_err_t ArducamOv2640::init()
{
  spi_bus_config_t bus{};
  bus.mosi_io_num = m_config.pins.mosi;
  bus.miso_io_num = m_config.pins.miso;
  bus.sclk_io_num = m_config.pins.sck;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = static_cast<int>(ARDUCAM_DMA_BYTES);
  ESP_RETURN_ON_ERROR(spi_bus_initialize(m_config.host, &bus, SPI_DMA_CH_AUTO), TAG,
                      "SPI bus init");

  spi_device_interface_config_t device{};
  device.mode = SPI_MODE;
  device.clock_speed_hz = SPI_CLOCK_HZ;
  device.spics_io_num = m_config.pins.cs;
  device.queue_size = 1;
  ESP_RETURN_ON_ERROR(spi_bus_add_device(m_config.host, &device, &m_spi), TAG, "SPI add device");

  uint8_t value{};
  ESP_RETURN_ON_ERROR(writeChip(CHIP_TEST, TEST_PATTERN), TAG, "write test register");
  ESP_RETURN_ON_ERROR(readChip(CHIP_TEST, value), TAG, "read test register");
  ESP_RETURN_ON_FALSE(value == TEST_PATTERN, ESP_ERR_INVALID_RESPONSE, TAG,
                      "test register read 0x%02X, expected 0x%02X: check the SPI wiring", value,
                      TEST_PATTERN);
  ESP_RETURN_ON_ERROR(readChip(CHIP_VERSION, value), TAG, "read version");
  ESP_LOGI(TAG, "ArduChip version 0x%02X", value);
  ESP_RETURN_ON_ERROR(writeChip(CHIP_CAPTURE, ONE_FRAME), TAG, "set one frame per capture");

  ESP_RETURN_ON_ERROR(i2c_master_probe(m_i2cBus, OV2640_ADDRESS, PROBE_TIMEOUT_MS), TAG,
                      "probe sensor");
  i2c_device_config_t sensor{};
  sensor.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  sensor.device_address = OV2640_ADDRESS;
  sensor.scl_speed_hz = SCCB_SPEED_HZ;
  ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(m_i2cBus, &sensor, &m_sensor), TAG, "add sensor");

  uint8_t version{};
  ESP_RETURN_ON_ERROR(readSensor(ov2640::BANK_SENSOR, ov2640::PID, value), TAG, "read PID");
  ESP_RETURN_ON_ERROR(readSensor(ov2640::BANK_SENSOR, ov2640::VER, version), TAG, "read VER");
  ESP_RETURN_ON_FALSE(value == ov2640::PID_OV2640, ESP_ERR_INVALID_RESPONSE, TAG,
                      "sensor ID 0x%02X%02X, expected 0x26xx (OV2640)", value, version);
  ESP_LOGI(TAG, "sensor OV2640, ID 0x%02X%02X", value, version);

  ESP_RETURN_ON_ERROR(writeSensor(ov2640::BANK_SENSOR, ov2640::COM7, ov2640::COM7_RESET), TAG,
                      "reset sensor");
  m_bank.reset(); // the reset returns the bank select to its default
  vTaskDelay(pdMS_TO_TICKS(RESET_DELAY_MS));
  ESP_RETURN_ON_ERROR(writeTable(ov2640::INIT), TAG, "init registers");
  ESP_RETURN_ON_ERROR(writeTable(ov2640::JPEG), TAG, "JPEG registers");
  m_settings = core::CameraSettings_t{};
  ESP_RETURN_ON_ERROR(writeMode(core::Resolution::VGA_640x480), TAG, "VGA mode");
  m_settleFrames = MODE_SETTLE_FRAMES;
  m_ready = true;
  return ESP_OK;
}
// NOLINTEND(misc-const-correctness)

bool ArducamOv2640::configure(const core::CameraSettings_t& settings)
{
  if (!m_ready)
  {
    return false;
  }
  const core::CameraLimits_t range{limits()};
  const core::CameraSettings_t previous{m_settings};
  m_settings = settings;
  m_settings.exposureUs = std::clamp(settings.exposureUs, range.exposureMinUs, range.exposureMaxUs);
  m_settings.gain = std::clamp(settings.gain, 1.0F, range.gainMax);
  if (const esp_err_t err{writeExposure()}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "configure: %s", esp_err_to_name(err));
    m_settings = previous;
    return false;
  }
  m_settleFrames = std::max(m_settleFrames, CONFIGURE_SETTLE_FRAMES);
  return true;
}

/// @details The minimum is one UXGA line (the longer line), rounded up; the maximum is the
/// SVGA mode's longest exposure (the shorter frame), rounded down. Both convert to at least
/// one line and at most a frame in either mode.
core::CameraLimits_t ArducamOv2640::limits() const
{
  const uint64_t clockHz{m_config.sensorClockHz};
  const uint64_t uxgaLine{uint64_t{ov2640::UXGA_LINE_CLOCKS} * US_PER_S};
  const uint64_t svgaFrame{uint64_t{maxLines(core::Resolution::VGA_640x480)} *
                           ov2640::SVGA_LINE_CLOCKS * US_PER_S};
  return {.exposureMinUs = static_cast<uint32_t>((uxgaLine + clockHz - 1) / clockHz),
          .exposureMaxUs = static_cast<uint32_t>(svgaFrame / clockHz),
          .gainMax = GAIN_MAX};
}

uint32_t ArducamOv2640::exposureLines(uint32_t exposureUs, core::Resolution resolution) const
{
  const uint64_t perLine{uint64_t{lineClocks(resolution)} * US_PER_S};
  const uint64_t lines{((uint64_t{exposureUs} * m_config.sensorClockHz) + (perLine / 2)) / perLine};
  return static_cast<uint32_t>(std::clamp<uint64_t>(lines, 1, maxLines(resolution)));
}

bool ArducamOv2640::startCapture(core::Resolution resolution)
{
  endBurst();
  m_capture = Capture::NONE;
  if (!m_ready)
  {
    return false;
  }
  if (m_mode != resolution)
  {
    if (const esp_err_t err{writeMode(resolution)}; err != ESP_OK)
    {
      ESP_LOGE(TAG, "mode change: %s", esp_err_to_name(err));
      m_mode.reset(); // partly written: rewrite it in full next time
      return false;
    }
    m_settleFrames = std::max(m_settleFrames, MODE_SETTLE_FRAMES);
  }
  if (const esp_err_t err{triggerCapture()}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "trigger: %s", esp_err_to_name(err));
    return false;
  }
  m_capture = Capture::CAPTURING;
  return true;
}

/// @details One status read per call. A done frame that is still settling is dropped by
/// triggering the next, so the sensor's first frames after a change never reach the caller.
std::optional<std::size_t> ArducamOv2640::frameSize()
{
  if (m_capture == Capture::READY)
  {
    return m_frameBytes;
  }
  if (m_capture != Capture::CAPTURING)
  {
    return 0;
  }
  uint8_t status{};
  if (const esp_err_t err{readChip(CHIP_STATUS, status)}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "read status: %s", esp_err_to_name(err));
    m_capture = Capture::NONE;
    return 0;
  }
  if ((status & STATUS_DONE) == 0)
  {
    return std::nullopt;
  }
  if (m_settleFrames > 0)
  {
    --m_settleFrames;
    if (const esp_err_t err{triggerCapture()}; err != ESP_OK)
    {
      ESP_LOGE(TAG, "trigger: %s", esp_err_to_name(err));
      m_capture = Capture::NONE;
      return 0;
    }
    return std::nullopt;
  }

  uint8_t low{};
  uint8_t mid{};
  uint8_t high{};
  if (readChip(CHIP_SIZE_LOW, low) != ESP_OK || readChip(CHIP_SIZE_MID, mid) != ESP_OK ||
      readChip(CHIP_SIZE_HIGH, high) != ESP_OK)
  {
    ESP_LOGE(TAG, "read FIFO length failed");
    m_capture = Capture::NONE;
    return 0;
  }
  const uint8_t highMask{m_config.fifoLimitBytes > MINI_LENGTH_SPAN ? SIZE_HIGH_MASK_PLUS
                                                                    : SIZE_HIGH_MASK_MINI};
  const std::size_t length{std::size_t{low} | (std::size_t{mid} << 8U) |
                           (std::size_t{static_cast<uint8_t>(high & highMask)} << 16U)};
  if (length == 0 || length >= m_config.fifoLimitBytes)
  {
    ESP_LOGW(TAG, "FIFO length %u refused (limit %u)", static_cast<unsigned>(length),
             static_cast<unsigned>(m_config.fifoLimitBytes));
    m_capture = Capture::NONE;
    return 0;
  }
  m_frameBytes = length;
  m_remaining = length;
  // One byte more than the frame: the Mini 2MP sends a dummy byte first, which the first
  // fill detects and skips. On boards without it the extra byte is past the frame's end.
  m_unclocked = length + 1;
  m_firstFill = true;
  m_dmaBegin = 0;
  m_dmaEnd = 0;
  m_capture = Capture::READY;
  return length;
}

/// @details The burst opens on the first call and stays open (CS low, bus held) across calls
/// until the frame's last fill, so the FIFO's read pointer and its dummy byte are handled
/// once per frame.
std::size_t ArducamOv2640::read(std::span<std::byte> out)
{
  if (m_capture != Capture::READY)
  {
    return 0;
  }
  std::size_t copied{};
  while (copied < out.size() && m_remaining > 0)
  {
    if (m_dmaBegin == m_dmaEnd)
    {
      esp_err_t err{m_unclocked == 0 ? ESP_ERR_INVALID_SIZE : ESP_OK};
      if (err == ESP_OK && !m_burst)
      {
        err = beginBurst();
      }
      if (err == ESP_OK)
      {
        err = fillBuffer();
      }
      if (err == ESP_OK && m_firstFill)
      {
        m_firstFill = false;
        if (m_dma[0] == JPEG_MARKER && m_dma[1] == JPEG_SOI)
        {
          m_dmaBegin = 0;
        }
        else if (m_dma[1] == JPEG_MARKER && m_dma[2] == JPEG_SOI)
        {
          m_dmaBegin = 1; // the Mini 2MP's dummy byte
        }
        else
        {
          ESP_LOGW(TAG, "frame starts %02X %02X %02X, not a JPEG", m_dma[0], m_dma[1], m_dma[2]);
          err = ESP_ERR_INVALID_RESPONSE;
        }
      }
      if (err != ESP_OK)
      {
        ESP_LOGE(TAG, "read FIFO: %s", esp_err_to_name(err));
        endBurst();
        m_capture = Capture::NONE;
        m_remaining = 0;
        return copied;
      }
    }
    const std::size_t count{std::min({out.size() - copied, m_dmaEnd - m_dmaBegin, m_remaining})};
    const std::span<const uint8_t> source{std::span{m_dma}.subspan(m_dmaBegin, count)};
    std::ranges::copy(std::as_bytes(source), out.subspan(copied, count).begin());
    copied += count;
    m_dmaBegin += count;
    m_remaining -= count;
  }
  if (m_remaining == 0)
  {
    endBurst();
    m_capture = Capture::NONE;
  }
  return copied;
}

std::size_t ArducamOv2640::fifoLimitBytes() const
{
  return m_config.fifoLimitBytes;
}

// NOLINTBEGIN(misc-const-correctness): ESP_RETURN_ON_ERROR declares a non-const local.
esp_err_t ArducamOv2640::writeExposure()
{
  if (m_settings.autoExposure)
  {
    return writeSensor(ov2640::BANK_SENSOR, ov2640::COM8, ov2640::COM8_AUTO);
  }
  if (!m_mode)
  {
    return ESP_ERR_INVALID_STATE;
  }
  // AEC[15:0]: REG45[5:0] holds bits 15:10, AEC bits 9:2, REG04[1:0] bits 1:0.
  const uint32_t lines{exposureLines(m_settings.exposureUs, *m_mode)};
  ESP_RETURN_ON_ERROR(writeSensor(ov2640::BANK_SENSOR, ov2640::COM8, ov2640::COM8_MANUAL), TAG,
                      "COM8");
  ESP_RETURN_ON_ERROR(writeSensor(ov2640::BANK_SENSOR, ov2640::GAIN, gainRegister(m_settings.gain)),
                      TAG, "GAIN");
  ESP_RETURN_ON_ERROR(writeSensor(ov2640::BANK_SENSOR, ov2640::REG04,
                                  static_cast<uint8_t>(ov2640::REG04_BASE | (lines & 0x03U))),
                      TAG, "REG04");
  ESP_RETURN_ON_ERROR(
      writeSensor(ov2640::BANK_SENSOR, ov2640::AEC, static_cast<uint8_t>((lines >> 2U) & 0xFFU)),
      TAG, "AEC");
  ESP_RETURN_ON_ERROR(
      writeSensor(ov2640::BANK_SENSOR, ov2640::REG45, static_cast<uint8_t>((lines >> 10U) & 0x3FU)),
      TAG, "REG45");
  return ESP_OK;
}

/// @details The order follows esp32-camera's `set_window`: DSP bypassed while the mode and
/// window change, clocks, DSP back on, a short settle, then JPEG output again.
esp_err_t ArducamOv2640::writeMode(core::Resolution resolution)
{
  const bool uxga{resolution == core::Resolution::UXGA_1600x1200};
  ESP_RETURN_ON_ERROR(writeSensor(ov2640::BANK_DSP, ov2640::R_BYPASS, ov2640::R_BYPASS_SKIP), TAG,
                      "bypass DSP");
  ESP_RETURN_ON_ERROR(uxga ? writeTable(ov2640::MODE_UXGA) : writeTable(ov2640::MODE_VGA), TAG,
                      "mode registers");
  ESP_RETURN_ON_ERROR(writeSensor(ov2640::BANK_SENSOR, ov2640::CLKRC, ov2640::CLKRC_JPEG), TAG,
                      "CLKRC");
  ESP_RETURN_ON_ERROR(writeSensor(ov2640::BANK_DSP, ov2640::R_DVP_SP,
                                  uxga ? ov2640::UXGA_DVP_DIVIDER : ov2640::SVGA_DVP_DIVIDER),
                      TAG, "R_DVP_SP");
  ESP_RETURN_ON_ERROR(writeSensor(ov2640::BANK_DSP, ov2640::R_BYPASS, ov2640::R_BYPASS_DSP), TAG,
                      "enable DSP");
  vTaskDelay(pdMS_TO_TICKS(MODE_DELAY_MS));
  ESP_RETURN_ON_ERROR(writeTable(ov2640::JPEG), TAG, "JPEG registers");
  ESP_RETURN_ON_ERROR(
      writeSensor(ov2640::BANK_DSP, ov2640::QS, uxga ? ov2640::UXGA_QUALITY : ov2640::VGA_QUALITY),
      TAG, "QS");
  m_mode = resolution;
  // The manual exposure is in lines, which differ per mode.
  ESP_RETURN_ON_ERROR(writeExposure(), TAG, "exposure");
  return ESP_OK;
}
// NOLINTEND(misc-const-correctness)

esp_err_t ArducamOv2640::writeTable(std::span<const std::array<uint8_t, 2>> table)
{
  for (const std::array<uint8_t, 2>& entry : table)
  {
    const esp_err_t err{entry[0] == ov2640::BANK_SEL
                            ? selectBank(entry[1])
                            : writeSensor(m_bank.value_or(ov2640::BANK_DSP), entry[0], entry[1])};
    if (err != ESP_OK)
    {
      return err;
    }
  }
  return ESP_OK;
}

esp_err_t ArducamOv2640::selectBank(uint8_t bank)
{
  if (m_bank == bank)
  {
    return ESP_OK;
  }
  const std::array<uint8_t, 2> bytes{ov2640::BANK_SEL, bank};
  const esp_err_t err{i2c_master_transmit(m_sensor, bytes.data(), bytes.size(), SCCB_TIMEOUT_MS)};
  if (err == ESP_OK)
  {
    m_bank = bank;
  }
  else
  {
    m_bank.reset();
  }
  return err;
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): register access, named so.
esp_err_t ArducamOv2640::writeSensor(uint8_t bank, uint8_t reg, uint8_t value)
{
  if (const esp_err_t err{selectBank(bank)}; err != ESP_OK)
  {
    return err;
  }
  const std::array<uint8_t, 2> bytes{reg, value};
  return i2c_master_transmit(m_sensor, bytes.data(), bytes.size(), SCCB_TIMEOUT_MS);
}

/// @details SCCB has no repeated start, so the register address goes in one transfer and the
/// value comes back in another.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): register access, named so.
esp_err_t ArducamOv2640::readSensor(uint8_t bank, uint8_t reg, uint8_t& value)
{
  if (const esp_err_t err{selectBank(bank)}; err != ESP_OK)
  {
    return err;
  }
  if (const esp_err_t err{i2c_master_transmit(m_sensor, &reg, 1, SCCB_TIMEOUT_MS)}; err != ESP_OK)
  {
    return err;
  }
  return i2c_master_receive(m_sensor, &value, 1, SCCB_TIMEOUT_MS);
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): register access, named so.
esp_err_t ArducamOv2640::writeChip(uint8_t reg, uint8_t value)
{
  spi_transaction_t transaction{};
  transaction.flags = static_cast<uint32_t>(SPI_TRANS_USE_TXDATA);
  transaction.length = 16;
  transaction.tx_data[0] = static_cast<uint8_t>(reg | CHIP_WRITE);
  transaction.tx_data[1] = value;
  return spi_device_polling_transmit(m_spi, &transaction);
}

esp_err_t ArducamOv2640::readChip(uint8_t reg, uint8_t& value)
{
  spi_transaction_t transaction{};
  transaction.flags = static_cast<uint32_t>(SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA);
  transaction.length = 16;
  transaction.tx_data[0] = static_cast<uint8_t>(reg & 0x7FU);
  transaction.tx_data[1] = 0;
  const esp_err_t err{spi_device_polling_transmit(m_spi, &transaction)};
  value = transaction.rx_data[1];
  return err;
}

// NOLINTBEGIN(misc-const-correctness): ESP_RETURN_ON_ERROR declares a non-const local.
esp_err_t ArducamOv2640::triggerCapture()
{
  ESP_RETURN_ON_ERROR(writeChip(CHIP_FIFO, FIFO_CLEAR_DONE | FIFO_RESET_WRITE | FIFO_RESET_READ),
                      TAG, "clear FIFO");
  ESP_RETURN_ON_ERROR(writeChip(CHIP_FIFO, FIFO_START), TAG, "start capture");
  return ESP_OK;
}
// NOLINTEND(misc-const-correctness)

esp_err_t ArducamOv2640::beginBurst()
{
  // CS can stay low between transactions only while the device holds the bus; the wait must
  // be portMAX_DELAY, and returns at once since no other device is on this host.
  if (const esp_err_t err{spi_device_acquire_bus(m_spi, portMAX_DELAY)}; err != ESP_OK)
  {
    return err;
  }
  spi_transaction_t transaction{};
  transaction.flags = static_cast<uint32_t>(SPI_TRANS_USE_TXDATA | SPI_TRANS_CS_KEEP_ACTIVE);
  transaction.length = 8;
  transaction.tx_data[0] = CHIP_BURST;
  if (const esp_err_t err{spi_device_polling_transmit(m_spi, &transaction)}; err != ESP_OK)
  {
    spi_device_release_bus(m_spi);
    return err;
  }
  m_burst = true;
  return ESP_OK;
}

/// @details Interrupt-driven (`spi_device_transmit`), so the camera task sleeps while the
/// bytes clock, about 4 ms per full buffer at 8 MHz.
esp_err_t ArducamOv2640::fillBuffer()
{
  const std::size_t count{std::min(m_dma.size(), roundUpDma(m_unclocked))};
  const bool last{count >= m_unclocked};
  spi_transaction_t transaction{};
  transaction.flags = last ? 0U : static_cast<uint32_t>(SPI_TRANS_CS_KEEP_ACTIVE);
  transaction.length = count * 8;
  transaction.rxlength = count * 8;
  transaction.tx_buffer = nullptr;
  transaction.rx_buffer = m_dma.data();
  if (const esp_err_t err{spi_device_transmit(m_spi, &transaction)}; err != ESP_OK)
  {
    endBurst();
    return err;
  }
  m_unclocked -= std::min(count, m_unclocked);
  m_dmaBegin = 0;
  m_dmaEnd = count;
  if (last)
  {
    spi_device_release_bus(m_spi);
    m_burst = false;
  }
  return ESP_OK;
}

void ArducamOv2640::endBurst()
{
  if (!m_burst)
  {
    return;
  }
  // A transaction without CS_KEEP_ACTIVE is what raises CS; one more FIFO byte is harmless,
  // since the frame is being abandoned or is already read out.
  spi_transaction_t transaction{};
  transaction.flags = static_cast<uint32_t>(SPI_TRANS_USE_RXDATA);
  transaction.length = 8;
  if (const esp_err_t err{spi_device_polling_transmit(m_spi, &transaction)}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "end burst: %s", esp_err_to_name(err));
  }
  spi_device_release_bus(m_spi);
  m_burst = false;
  m_dmaBegin = 0;
  m_dmaEnd = 0;
}

} // namespace esp32
