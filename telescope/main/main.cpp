/// @file
/// ESP32 entry point and composition root.

#include "core/axis/axis.hpp"
#include "core/config/config.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/gps/gps.hpp"
#include "core/link_state.hpp"
#include "core/log/event_logger.hpp"
#include "core/log/log_forwarder.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/telemetry/telemetry.hpp"
#include "esp32/arducam_ov2640.hpp"
#include "esp32/esp_firmware_target.hpp"
#include "esp32/esp_log_source.hpp"
#include "esp32/gpio_digital_input.hpp"
#include "esp32/i2c_bus.hpp"
#include "esp32/imu_reader.hpp"
#include "esp32/mcpwm_pulse_capture.hpp"
#include "esp32/mcpwm_pwm_output.hpp"
#include "esp32/mpu6050.hpp"
#include "esp32/nvs_settings_store.hpp"
#include "esp32/qmc5883p.hpp"
#include "esp32/runtime.hpp"
#include "esp32/uart_byte_stream.hpp"
#include "esp32/wifi_ap.hpp"
#include "runtime/camera_runner.hpp"
#include "runtime/ota_service.hpp"

#include <driver/mcpwm_cap.h>
#include <driver/spi_master.h>
#include <esp_app_desc.h>
#include <esp_check.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <sdkconfig.h>

#include <cstddef>
#include <cstdint>
#include <span>

namespace
{
constexpr const char* TAG = "main";

/// Provisional wiring; docs/architecture/07-hardware.md lists it.
namespace pins
{
constexpr int AZ_CONTROL{18};
constexpr int AZ_FEEDBACK{19};
constexpr int EL_CONTROL{25};
constexpr int EL_FEEDBACK{26};
constexpr int FOCUS_CONTROL{27};
constexpr int FOCUS_FEEDBACK{13};
constexpr int EL_LOW_SWITCH{32};
constexpr int EL_HIGH_SWITCH{33};
constexpr int FOCUS_LOW_SWITCH{4};
constexpr int FOCUS_HIGH_SWITCH{5};
constexpr int I2C_SDA{21};
constexpr int I2C_SCL{22};
constexpr int GPS_RX{16};
constexpr int CAMERA_SCK{14};
constexpr int CAMERA_MOSI{23};
constexpr int CAMERA_MISO{34}; ///< Input-only GPIO, which suits the ArduCAM's data out.
constexpr int CAMERA_CS{15};
} // namespace pins

/// The ArduCAM camera: SPI2 (HSPI) through the GPIO matrix, its FIFO size from the build config.
constexpr esp32::ArducamConfig_t CAMERA_CONFIG{
    .host = SPI2_HOST,
    .pins = {.sck = pins::CAMERA_SCK,
             .mosi = pins::CAMERA_MOSI,
             .miso = pins::CAMERA_MISO,
             .cs = pins::CAMERA_CS},
    .fifoLimitBytes = std::size_t{CONFIG_TELESCOPE_CAMERA_FIFO_BYTES},
    // Provisional: the clock the ArduCAM board feeds the OV2640. Exposure conversion and the
    // exposure range scale with it; confirm on the bench from the frame period.
    .sensorClockHz = 24'000'000};

/// MCPWM group shared by every axis.
constexpr int MCPWM_GROUP{0};

// Provisional defaults: the servo bench calibration on every axis (gear ratio 1). The config
// store boots from what was saved, or from these when nothing valid is stored.

/// Every axis: the bench servo (see bench/common/include/bench/bench.hpp).
constexpr core::AxisConfig_t AXIS_CONFIG{
    .feedback = {.dutyMin = 0.029,
                 .dutyMax = 0.971,
                 .periodMinUs = 950,
                 .periodMaxUs = 1250,
                 .staleTimeoutUs = 60'000,
                 .maxShaftSpeedDps = 900.0},
    .pid = {.kP = 0.01, .kD = 0.0005, .integralLimit = 0.2, .derivativeFilterUs = 20'000},
    .output = {.centerUs = 1506,
               .deadbandUs = 30,
               .maxOffsetUs = 220,
               .minSpeedDps = 45.0,
               .maxSpeedDps = 710.0},
    .gearRatio = 1.0,
    .reversed = false,
    .holdBandDeg = 3.0,
};

/// Shaper settle tolerance: the hold band.
constexpr core::ShaperConfig_t SHAPER_CONFIG{.settleToleranceDeg = AXIS_CONFIG.holdBandDeg};

/// Control loop defaults (bench values, provisional).
constexpr core::ControlLoopConfig_t CONFIG{
    .supervisor = {.horizonLimitDeg = 10.0,
                   .horizonHysteresisDeg = 2.0,
                   .caps = {{{.maxRateDps = 90.0, .maxAccelDps2 = 180.0},
                             {.maxRateDps = 30.0, .maxAccelDps2 = 60.0},
                             {.maxRateDps = 30.0, .maxAccelDps2 = 60.0}}},
                   .imuImplausibleTimeoutUs = 500'000,
                   .settleTimeoutUs = 5'000'000},
    .imu = {.gravityToleranceG = 0.1, .filterTimeConstantUs = 100'000, .staleTimeoutUs = 200'000},
    .axes = {AXIS_CONFIG, AXIS_CONFIG, AXIS_CONFIG},
    .shapers = {SHAPER_CONFIG, SHAPER_CONFIG, SHAPER_CONFIG},
};

/// Every tunable's default: the control loop's, plus the network's and GPS's boot values.
constexpr core::Config_t DEFAULTS{
    .control = CONFIG,
    .network = {.telemetryRateHz = 10.0F, .linkSilenceTimeoutUs = 3'000'000},
    .gps = {.staleTimeoutUs = 5'000'000},
    .logForwarder = {.minLevel = starfinder_LogLevel_LOG_LEVEL_INFO, .linesPerStep = 16},
};

/// The application's per-tick hooks: state changes are recorded for the log forwarder, which
/// formats and sends them from the network task. The OTA session is ticked by `esp32::Runtime`,
/// so no OTA failure is reported here.
class MainHooks final : public esp32::ControlHooks
{
public:
  /// @param[in] events records what changed from tick to tick; must outlive the hooks.
  explicit MainHooks(core::TickEventDetector& events) : m_events{events} {}

  core::TickInputs_t inputs(uint64_t /*nowUs*/, core::LinkState link) override
  {
    return {.link = link, .otaFailed = false};
  }

  void ticked(const core::ControlSnapshot_t& snapshot,
              std::span<const core::IntentResult_t> /*results*/) override
  {
    m_events.observe(snapshot);
  }

private:
  core::TickEventDetector& m_events; ///< Control task only.
};
} // namespace

/// ESP-IDF application entry point, called once the scheduler is running.
// NOLINTBEGIN(misc-const-correctness): ESP_ERROR_CHECK declares a non-const local.
extern "C" void app_main()
{
  const char* version = esp_app_get_description()->version;
  ESP_LOGI(TAG, "Telescope firmware %s", version);

  // Capture the log before anything else can log; lines are forwarded once a client connects.
  static esp32::EspLogSource logSource;
  logSource.install();

  esp32::startNvs();
  static esp32::NvsSettingsStore settings;
  static core::ConfigStore config{DEFAULTS, settings};
  if (const auto& field{config.invalidField()})
  {
    ESP_LOGW(TAG, "config: %s (%s), booting on defaults",
             core::sourceName(config.snapshot().source), field->data());
  }
  else
  {
    ESP_LOGI(TAG, "config: %s", core::sourceName(config.snapshot().source));
  }

  static core::TickEventDetector tickEvents;
  static core::NetworkEventDetector networkEvents;
  networkEvents.bootConfig(static_cast<uint64_t>(esp_timer_get_time()), config.snapshot());
  static core::LogForwarder forwarder{logSource,
                                      core::toCoreLevel(config.current().logForwarder.minLevel),
                                      config.current().logForwarder.linesPerStep};

  // The session reads the running image's pending-verify state here, before anything can
  // confirm it.
  static esp32::EspFirmwareTarget firmware;
  static runtime::OtaService ota{firmware};

  static esp32::McpwmPwmOutput azPwm{pins::AZ_CONTROL, MCPWM_GROUP};
  static esp32::McpwmPwmOutput elPwm{pins::EL_CONTROL, MCPWM_GROUP};
  static esp32::McpwmPwmOutput focusPwm{pins::FOCUS_CONTROL, MCPWM_GROUP};
  ESP_ERROR_CHECK(azPwm.init());
  ESP_ERROR_CHECK(elPwm.init());
  ESP_ERROR_CHECK(focusPwm.init());

  mcpwm_cap_timer_handle_t captureTimer{};
  mcpwm_capture_timer_config_t timerConfig{};
  timerConfig.group_id = MCPWM_GROUP;
  timerConfig.clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
  ESP_ERROR_CHECK(mcpwm_new_capture_timer(&timerConfig, &captureTimer));
  static esp32::McpwmPulseCapture azCapture{pins::AZ_FEEDBACK, captureTimer};
  static esp32::McpwmPulseCapture elCapture{pins::EL_FEEDBACK, captureTimer};
  static esp32::McpwmPulseCapture focusCapture{pins::FOCUS_FEEDBACK, captureTimer};
  ESP_ERROR_CHECK(azCapture.init());
  ESP_ERROR_CHECK(elCapture.init());
  ESP_ERROR_CHECK(focusCapture.init());
  ESP_ERROR_CHECK(mcpwm_capture_timer_enable(captureTimer));
  ESP_ERROR_CHECK(mcpwm_capture_timer_start(captureTimer));

  static esp32::GpioDigitalInput elLow{pins::EL_LOW_SWITCH};
  static esp32::GpioDigitalInput elHigh{pins::EL_HIGH_SWITCH};
  static esp32::GpioDigitalInput focusLow{pins::FOCUS_LOW_SWITCH};
  static esp32::GpioDigitalInput focusHigh{pins::FOCUS_HIGH_SWITCH};
  ESP_ERROR_CHECK(elLow.init());
  ESP_ERROR_CHECK(elHigh.init());
  ESP_ERROR_CHECK(focusLow.init());
  ESP_ERROR_CHECK(focusHigh.init());

  // Without a working accelerometer the IMU stays implausible and the supervisor faults, so a
  // failure here is logged and the firmware keeps running.
  const esp32::ImuMounting_t mounting{esp32::imuMountingFromConfig()};
  i2c_master_bus_handle_t i2cBus{esp32::startI2cBus(pins::I2C_SDA, pins::I2C_SCL)};
  static esp32::Mpu6050 accel{i2cBus};
  static esp32::Qmc5883p mag{i2cBus};
  static esp32::ImuReader imu{accel, mag, mounting};
  if (const esp_err_t err{accel.init()}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "imu: accelerometer init failed (%s)", esp_err_to_name(err));
  }
  if (const esp_err_t err{mag.init()}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "imu: magnetometer init failed (%s)", esp_err_to_name(err));
  }
  // The camera's sensor is on the same bus; it is set up before the IMU task starts using it.
  // Without a working camera only its requests fail, so a failure here is logged and the
  // firmware keeps running.
  static esp32::ArducamOv2640 camera{CAMERA_CONFIG, i2cBus};
  if (const esp_err_t err{camera.init()}; err != ESP_OK)
  {
    ESP_LOGE(TAG, "camera: init failed (%s)", esp_err_to_name(err));
  }
  static runtime::CameraRunner cameraRunner{camera};
  imu.start();

  static esp32::UartByteStream gpsStream{pins::GPS_RX};
  ESP_ERROR_CHECK(gpsStream.init());
  static core::Gps gps{config.current().gps, gpsStream};

  static core::ControlLoop loop{config.current().control,
                                {.az = {.capture = azCapture, .pwm = azPwm},
                                 .el = {.capture = elCapture, .pwm = elPwm},
                                 .focus = {.capture = focusCapture, .pwm = focusPwm},
                                 .elLow = elLow,
                                 .elHigh = elHigh,
                                 .focusLow = focusLow,
                                 .focusHigh = focusHigh,
                                 .imu = imu,
                                 .ota = &ota}};
  static MainHooks hooks{tickEvents};
  static core::Telemetry telemetry{version, config.current().network.telemetryRateHz};
  static core::CommandDispatcher dispatcher{version, telemetry, config, &cameraRunner};
  static esp32::Runtime runtime{
      loop,
      hooks,
      dispatcher,
      telemetry,
      config,
      gps,
      ota,
      {.forwarder = forwarder, .tickEvents = tickEvents, .networkEvents = networkEvents},
      cameraRunner};

  esp32::startWifiAp();
  runtime.start();
}
// NOLINTEND(misc-const-correctness)
