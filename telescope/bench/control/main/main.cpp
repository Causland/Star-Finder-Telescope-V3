/// @file
/// Control-loop bench: runs core::ControlLoop at 100 Hz on the ESP32. Azimuth and elevation
/// are real Feedback 360s through the firmware's drivers; focus is a virtual servo, so the
/// supervisor sees healthy feedback on every axis. The elevation limit switches are real;
/// focus's read open. The IMU is real, with a console override. Commands on the serial console
/// become intents; results, mode changes, and CSV rows are printed. It runs on the shared runtime
/// (esp32::Runtime), so the Wi-Fi command link serves it too. See ../README.md.

#include "bench/bench.hpp"
#include "bench/console.hpp"
#include "bench/csv_printer.hpp"
#include "core/axis/axis.hpp"
#include "core/axis_id.hpp"
#include "core/config/config.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/gps/gps.hpp"
#include "core/hw/byte_stream.hpp"
#include "core/hw/camera_sensor.hpp"
#include "core/hw/digital_input.hpp"
#include "core/hw/imu_sensor.hpp"
#include "core/hw/pulse_capture.hpp"
#include "core/hw/pwm_output.hpp"
#include "core/link_state.hpp"
#include "core/log/event_logger.hpp"
#include "core/log/log_capture.hpp"
#include "core/log/log_forwarder.hpp"
#include "core/permit.hpp"
#include "core/reject_reason.hpp"
#include "core/setpoint/focus_control.hpp"
#include "core/setpoint/manual_control.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/telemetry/telemetry.hpp"
#include "core/trajectory/trajectory_executor.hpp"
#include "core/vec3.hpp"
#include "esp32/esp_firmware_target.hpp"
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
#include "runtime/control_runner.hpp"
#include "runtime/ota_service.hpp"

#include <esp_app_desc.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <numbers>
#include <optional>
#include <span>

namespace
{

using bench::AXIS_CONFIG;
using bench::nowUs;
using bench::parseDouble;
using bench::parseU32;
using bench::SHAPER_CONFIG;

/// GPIO wired to the elevation low limit switch (normally open, to ground).
constexpr int EL_LOW_SWITCH_GPIO{32};

/// GPIO wired to the elevation high limit switch (normally open, to ground).
constexpr int EL_HIGH_SWITCH_GPIO{33};

/// GPIO wired to the GPS receiver's TX pin.
constexpr int GPS_RX_GPIO{16};

/// Feedback 360 period (datasheet), in µs.
constexpr uint32_t FEEDBACK_PERIOD_US{1100};

/// Bench defaults: every axis is the bench servo. Caps are shaft degrees: az as the
/// servo bench default; el and focus slower, so they are easy to tell apart in the CSV.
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

/// Start of a `track` or `point` trajectory after the command, in µs: time for the
/// uploads to land and for the axes to slew to the first point.
constexpr uint64_t TRAJECTORY_LEAD_US{2'000'000};

/// Trajectory id the bench uses: a later `track` while one runs splices into it (D26).
constexpr uint32_t TRAJECTORY_ID{1};

/// Most points in one `track`, leaving room in the buffer for a splice anchor and the
/// point kept before it.
constexpr std::size_t MAX_TRACK_POINTS{core::TRAJECTORY_CAPACITY - 6};

using core::AZ;
using core::EL;
using core::FOCUS;

/// How the console sets the link state the supervisor sees.
enum class LinkMode : uint8_t
{
  AUTO,   ///< Follow the real command link.
  UP,     ///< Force connected.
  SILENT, ///< Force silent.
  DOWN,   ///< Force disconnected.
};

/// A servo simulated in software: pulses move a shaft along the bench servo's speed
/// curve, and the feedback reports that shaft as a Feedback 360 would.
class VirtualServo final : public core::PwmOutput, public core::PulseCapture
{
public:
  /// @param[in] curve the speed curve: center, deadband, and speeds at the ends.
  explicit VirtualServo(const core::OutputMapConfig_t& curve) : m_curve{curve} {}

  void setPulseUs(uint32_t widthUs) override
  {
    advance(nowUs());
    m_pulseUs = widthUs;
  }

  void stop() override
  {
    advance(nowUs());
    m_pulseUs.reset();
  }

  [[nodiscard]] std::optional<core::PulseSample_t> latest() override
  {
    const uint64_t atUs{nowUs()};
    advance(atUs);
    const double dutyMax{AXIS_CONFIG.feedback.dutyMax};
    const double wrappedDeg{std::fmod(std::fmod(m_shaftDeg, 360.0) + 360.0, 360.0)};
    const double duty{dutyMax - ((wrappedDeg / 360.0) * (dutyMax - AXIS_CONFIG.feedback.dutyMin))};
    return core::PulseSample_t{.highUs =
                                   static_cast<uint32_t>(std::lround(duty * FEEDBACK_PERIOD_US)),
                               .periodUs = FEEDBACK_PERIOD_US,
                               .atUs = atUs};
  }

private:
  /// Move the shaft at the current pulse's speed up to `atUs`.
  ///
  /// @param[in] atUs the time to move to, in µs.
  void advance(uint64_t atUs)
  {
    if (m_lastUs && m_pulseUs)
    {
      m_shaftDeg += speedDps(*m_pulseUs) * static_cast<double>(atUs - *m_lastUs) / 1e6;
    }
    m_lastUs = atUs;
  }

  /// Shaft speed for a pulse: zero in the deadband, then linear from the slowest to the
  /// fastest speed.
  ///
  /// @param[in] pulseUs the pulse width, in µs.
  [[nodiscard]] double speedDps(uint32_t pulseUs) const
  {
    const double offsetUs{static_cast<double>(pulseUs) - m_curve.centerUs};
    const double magnitudeUs{
        std::min(std::abs(offsetUs), static_cast<double>(m_curve.maxOffsetUs))};
    if (magnitudeUs <= m_curve.deadbandUs)
    {
      return 0.0;
    }
    const double span{static_cast<double>(m_curve.maxOffsetUs - m_curve.deadbandUs)};
    const double speed{m_curve.minSpeedDps + ((magnitudeUs - m_curve.deadbandUs) / span *
                                              (m_curve.maxSpeedDps - m_curve.minSpeedDps))};
    return offsetUs > 0.0 ? speed : -speed;
  }

  core::OutputMapConfig_t m_curve;   ///< Speed curve.
  double m_shaftDeg{};               ///< Simulated shaft angle, in degrees.
  std::optional<uint32_t> m_pulseUs; ///< Current pulse, or none while stopped.
  std::optional<uint64_t> m_lastUs;  ///< Time of the last update.
};

/// A limit switch that is never pressed: the focus axis's switches.
class OpenSwitch final : public core::DigitalInput
{
public:
  [[nodiscard]] bool active() override { return false; }
};

/// The camera the bench does not have: every call fails. The dispatcher refuses camera requests
/// before they get here; the runtime needs one to step.
class AbsentCamera final : public core::CameraSensor
{
public:
  [[nodiscard]] bool configure(const core::CameraSettings_t& /*settings*/) override
  {
    return false;
  }
  [[nodiscard]] core::CameraLimits_t limits() const override { return {}; }
  [[nodiscard]] bool startCapture(core::Resolution /*resolution*/) override { return false; }
  [[nodiscard]] std::optional<std::size_t> frameSize() override { return 0; }
  [[nodiscard]] std::size_t read(std::span<std::byte> /*out*/) override { return 0; }
  [[nodiscard]] std::size_t fifoLimitBytes() const override { return 0; }
};

/// Where the bench's IMU samples come from.
enum class ImuMode : uint8_t
{
  REAL,   ///< The sensors.
  FORCED, ///< A tube elevation set from the console.
  BAD,    ///< None, as if the accelerometer stopped answering.
};

/// The real IMU with a console override. `read` runs in the control task; the setters in the
/// console task.
class BenchImu final : public core::ImuSensor
{
public:
  /// @param[in] sensor the real IMU; must outlive this object.
  explicit BenchImu(core::ImuSensor& sensor) : m_sensor{sensor} {}

  [[nodiscard]] std::optional<core::ImuSample_t> read() override
  {
    switch (m_mode.load())
    {
    case ImuMode::REAL:
      return m_sensor.read();
    case ImuMode::FORCED:
    {
      const double rad{m_forcedDeg.load() * std::numbers::pi / 180.0};
      return core::ImuSample_t{.accelG = {.x = std::sin(rad), .y = 0.0, .z = std::cos(rad)},
                               .magUT = std::nullopt,
                               .atUs = nowUs()};
    }
    case ImuMode::BAD:
      return std::nullopt;
    }
    return std::nullopt;
  }

  /// Choose where samples come from.
  ///
  /// @param[in] mode the source.
  void setMode(ImuMode mode) { m_mode.store(mode); }

  /// Report this tube elevation, in degrees, instead of the sensors'.
  ///
  /// @param[in] tubeDeg the tube elevation, in degrees.
  void force(double tubeDeg)
  {
    m_forcedDeg.store(tubeDeg);
    m_mode.store(ImuMode::FORCED);
  }

private:
  core::ImuSensor& m_sensor;                  ///< The real IMU.
  std::atomic<ImuMode> m_mode{ImuMode::REAL}; ///< Where samples come from.
  std::atomic<double> m_forcedDeg{45.0};      ///< Elevation reported in `FORCED`, in degrees.
};

/// Passes the GPS receiver's bytes through, printing each line while the console asks for it.
///
/// `read` runs in the network task; `setPrinting` in the console task.
class NmeaTee final : public core::ByteStream
{
public:
  /// @param[in] stream the receiver; must outlive this object.
  /// @param[in] printer where lines go; must outlive this object.
  NmeaTee(core::ByteStream& stream, bench::CsvPrinter& printer)
      : m_stream{stream}, m_printer{printer}
  {
  }

  [[nodiscard]] std::size_t read(std::span<std::byte> out) override
  {
    const std::size_t count{m_stream.read(out)};
    if (!m_printing.load())
    {
      m_length = 0;
      return count;
    }
    for (const std::byte byte : out.first(count))
    {
      add(static_cast<char>(byte));
    }
    return count;
  }

  /// Start or stop printing lines.
  ///
  /// @param[in] on true to print lines.
  void setPrinting(bool on) { m_printing.store(on); }

private:
  /// Add a byte to the line, printing it at a line end or when full: at a wrong baud rate line
  /// ends never come. Bytes that are not text print as `.`.
  ///
  /// @param[in] ch the byte.
  void add(char ch)
  {
    if (ch != '\r' && ch != '\n')
    {
      m_line.at(m_length++) = (ch >= ' ' && ch <= '~') ? ch : '.';
      if (m_length < m_line.size())
      {
        return;
      }
    }
    if (m_length > 0)
    {
      m_printer.post("nmea,%.*s\n", static_cast<int>(m_length), m_line.data());
      m_length = 0;
    }
  }

  core::ByteStream& m_stream;     ///< The receiver.
  bench::CsvPrinter& m_printer;   ///< Where lines go.
  std::atomic<bool> m_printing{}; ///< Print lines.
  std::array<char, 100> m_line{}; ///< The line so far; network task only.
  std::size_t m_length{};         ///< Bytes used in `m_line`; network task only.
};

/// Name of a mode, for printing.
///
/// @param[in] mode the mode.
const char* modeName(core::Mode mode)
{
  switch (mode)
  {
  case core::Mode::HOLD:
    return "hold";
  case core::Mode::MANUAL:
    return "manual";
  case core::Mode::TRAJECTORY:
    return "trajectory";
  case core::Mode::FAULT:
    return "fault";
  case core::Mode::UPDATING:
    return "updating";
  }
  return "?";
}

/// Name of a fault cause, for printing.
///
/// @param[in] reason the fault cause; none when not in Fault.
const char* faultName(const std::optional<core::FaultReason_t>& reason)
{
  if (!reason)
  {
    return "";
  }
  switch (reason->kind)
  {
  case core::FaultKind::FEEDBACK_LOST:
    return reason->axis == core::AxisId::AZ   ? "feedback_lost_az"
           : reason->axis == core::AxisId::EL ? "feedback_lost_el"
                                              : "feedback_lost_focus";
  case core::FaultKind::IMU_IMPLAUSIBLE:
    return "imu_implausible";
  case core::FaultKind::LIMIT_SWITCH_STUCK:
    return "limit_switch_stuck";
  }
  return "?";
}

/// Name of a refusal reason, for printing.
///
/// @param[in] reason the refusal reason.
const char* reasonName(core::RejectReason reason)
{
  switch (reason)
  {
  case core::RejectReason::WRONG_MODE:
    return "wrong_mode";
  case core::RejectReason::TRAJECTORY_EMPTY:
    return "trajectory_empty";
  case core::RejectReason::ABORT_TRAJECTORY_FIRST:
    return "abort_trajectory_first";
  case core::RejectReason::STOP_MOTION_FIRST:
    return "stop_motion_first";
  case core::RejectReason::CLEAR_FAULT_FIRST:
    return "clear_fault_first";
  case core::RejectReason::NOT_IN_FAULT:
    return "not_in_fault";
  case core::RejectReason::FAULT_ACTIVE:
    return "fault_active";
  case core::RejectReason::AXES_MOVING:
    return "axes_moving";
  case core::RejectReason::POINT_IN_PAST:
    return "point_in_past";
  case core::RejectReason::OUT_OF_ORDER:
    return "out_of_order";
  case core::RejectReason::BUFFER_FULL:
    return "buffer_full";
  case core::RejectReason::ID_MISMATCH:
    return "id_mismatch";
  case core::RejectReason::BUSY:
    return "busy";
  case core::RejectReason::OTA_FAILED:
    return "ota_failed";
  case core::RejectReason::CAMERA_BUSY:
    return "camera_busy";
  case core::RejectReason::OUT_OF_RANGE:
    return "out_of_range";
  }
  return "?";
}

/// CSV columns.
constexpr const char* CSV_HEADER{
    "t_ms,mode,az_deg,az_sp,az_dps,az_pulse,az_ok,el_deg,el_sp,el_pulse,el_ok,el_low,el_high,"
    "el_perm,tube_deg,imu_ok,"
    "focus_deg,focus_sp,buffered,to_end_ms,tick_us\n"};

/// The bench: drivers, a virtual focus servo, the control loop on the shared runtime (which also
/// serves the Wi-Fi command link), a printer, and console commands. Its hooks add the
/// console's inputs and print every tick's results.
class Bench final : public esp32::ControlHooks
{
public:
  /// @param[in] servos the az and el servo drivers.
  /// @param[in] i2cBus the bus the accelerometer and magnetometer are on.
  /// @param[in] mounting how those sensors are mounted.
  /// @param[in] config the loaded config store; must outlive the bench.
  Bench(const bench::BenchServos& servos, i2c_master_bus_handle_t i2cBus,
        const esp32::ImuMounting_t& mounting, core::ConfigStore& config)
      : m_accel{i2cBus}, m_mag{i2cBus}, m_imuReader{m_accel, m_mag, mounting},
        m_loop{config.current().control,
               {.az = {.capture = servos.az.capture, .pwm = servos.az.pwm},
                .el = {.capture = servos.el.capture, .pwm = servos.el.pwm},
                .focus = {.capture = m_focusServo, .pwm = m_focusServo},
                .elLow = m_elLow,
                .elHigh = m_elHigh,
                .focusLow = m_open,
                .focusHigh = m_open,
                .imu = m_imu}},
        m_telemetry{esp_app_get_description()->version, config.current().network.telemetryRateHz},
        m_dispatcher{esp_app_get_description()->version, m_telemetry, config, nullptr},
        m_gps{config.current().gps, m_nmeaTee},
        m_forwarder{m_logCapture, core::toCoreLevel(config.current().logForwarder.minLevel),
                    config.current().logForwarder.linesPerStep},
        m_runtime{m_loop,
                  *this,
                  m_dispatcher,
                  m_telemetry,
                  config,
                  m_gps,
                  m_ota,
                  {.forwarder = m_forwarder,
                   .tickEvents = m_tickEvents,
                   .networkEvents = m_networkEvents},
                  m_cameraRunner}
  {
  }

  /// Start the printer, Wi-Fi, the runtime's tasks, and the console. Returns once they run.
  void start()
  {
    m_printer.start();
    ESP_ERROR_CHECK(m_elLow.init());
    ESP_ERROR_CHECK(m_elHigh.init());
    if (const esp_err_t err{m_accel.init()}; err != ESP_OK)
    {
      std::printf("accelerometer: no MPU-6050 at 0x%02X (%s)\n",
                  static_cast<unsigned>(esp32::MPU6050_ADDRESS), esp_err_to_name(err));
    }
    if (const esp_err_t err{m_mag.init()}; err != ESP_OK)
    {
      std::printf("magnetometer: no QMC5883P at 0x%02X (%s)\n",
                  static_cast<unsigned>(esp32::QMC5883P_ADDRESS), esp_err_to_name(err));
    }
    ESP_ERROR_CHECK(m_gpsStream.init());
    m_imuReader.start();
    esp32::startWifiAp();
    m_runtime.start();
    startConsole();
  }

  // --- Hooks (control task) ---

  core::TickInputs_t inputs(uint64_t atUs, core::LinkState link) override
  {
    m_tickStartUs = atUs;
    switch (m_linkMode.load())
    {
    case LinkMode::AUTO:
      break;
    case LinkMode::UP:
      link = core::LinkState::CONNECTED;
      break;
    case LinkMode::SILENT:
      link = core::LinkState::SILENT;
      break;
    case LinkMode::DOWN:
      link = core::LinkState::DISCONNECTED;
      break;
    }
    return {.link = link, .otaFailed = false};
  }

  void ticked(const core::ControlSnapshot_t& snap,
              std::span<const core::IntentResult_t> results) override
  {
    m_tickEvents.observe(snap);
    for (const core::IntentResult_t& result : results)
    {
      m_printer.post("result,%u,%s\n", static_cast<unsigned>(result.tag),
                     result.result ? "ok" : reasonName(result.result.error()));
    }
    if (snap.supervisor.mode != m_lastMode || snap.supervisor.faultReason != m_lastFault)
    {
      m_lastMode = snap.supervisor.mode;
      m_lastFault = snap.supervisor.faultReason;
      m_printer.post("mode,%s,%s\n", modeName(m_lastMode), faultName(m_lastFault));
    }
    m_azDeg.store(positionDeg(snap, AZ));
    m_elDeg.store(positionDeg(snap, EL));

    if (m_printer.rowDue())
    {
      postRow(snap, static_cast<uint32_t>(nowUs() - m_tickStartUs));
    }
  }

private:
  // --- Console (runs in the console task) ---

  void startConsole()
  {
    bench::Console console{"control>"};
    console.add(*this, "goto",
                "Manual go-to: az and el axis angles (el defaults to its current angle).",
                "<az_deg> [el_deg]", &Bench::cmdGoto);
    console.add(*this, "rate", "Manual rate move.", "<az_dps> [el_dps]", &Bench::cmdRate);
    console.add(*this, "stop", "StopManual: Manual -> Hold.", "", &Bench::cmdStop);
    console.add(*this, "track",
                "Upload a trajectory from here: az at a rate, points every step, starting in 2 s; "
                "then start it. While one runs, this splices a new future into it.",
                "<az_dps> <seconds> [step_s]", &Bench::cmdTrack);
    console.add(*this, "point",
                "Upload a one-point trajectory (a go-to) reached in <in_s>, and start it.",
                "<az_deg> <el_deg> <in_s>", &Bench::cmdPoint);
    console.add(*this, "abort", "AbortTrajectory: Trajectory -> Hold.", "", &Bench::cmdAbort);
    console.add(*this, "clear", "ClearFault: Fault -> Hold.", "", &Bench::cmdClear);
    console.add(*this, "focus", "Focus go-to (virtual focus axis).", "<deg>", &Bench::cmdFocus);
    console.add(*this, "jog", "Focus jog from the measured focus angle.", "<deg>", &Bench::cmdJog);
    console.add(*this, "tube",
                "Force the tube elevation the IMU reports (horizon at 10); imu real undoes it.",
                "<deg>", &Bench::cmdTube);
    console.add(*this, "imu",
                "IMU source: the real sensors, the forced elevation (ok), or no samples (bad).",
                "ok|bad|real", &Bench::cmdImu);
    console.add(
        *this, "link",
        "Set the link state the supervisor sees: auto follows the real link (no Wi-Fi client "
        "means disconnected; use up for console-only runs), or force one.",
        "auto|up|silent|down", &Bench::cmdLink);
    console.add(*this, "sample", "Print the real IMU's latest sample, count times at hz.",
                "[count 1-1000] [hz 1-50]", &Bench::cmdSample);
    console.add(*this, "gps", "Print every line the GPS receiver sends.", "on|off", &Bench::cmdGps);
    m_printer.addCommands(console);
    console.start();
  }

  /// Hand an intent to the runtime under a new local tag, and print the tag.
  ///
  /// @param[in] body the intent.
  /// @param[in] what what is printed after the tag.
  ///
  /// @return accepted, or `BUSY` if the runtime's queue is full.
  core::RequestResult send(const core::IntentBody& body, const char* what)
  {
    const core::Intent_t intent{.tag = runtime::LOCAL_TAG_BASE + ++m_nextTag, .body = body};
    const core::RequestResult result{m_runtime.submit(intent)};
    if (!result)
    {
      std::printf("busy: %s not sent\n", what);
      return result;
    }
    std::printf("sent,%u,%s\n", static_cast<unsigned>(intent.tag), what);
    return result;
  }

  int cmdGoto(int argc, char** argv)
  {
    const std::optional<double> az{argc >= 2 ? parseDouble(argv[1]) : std::nullopt};
    const std::optional<double> el{argc == 3 ? parseDouble(argv[2]) : m_elDeg.load()};
    if (!az || !el || argc > 3)
    {
      std::printf("usage: goto <az_deg> [el_deg]\n");
      return 1;
    }
    send(core::ManualMoveIntent_t{.target = core::AzEl_t{.azDeg = *az, .elDeg = *el}}, "goto");
    return 0;
  }

  int cmdRate(int argc, char** argv)
  {
    const std::optional<double> az{argc >= 2 ? parseDouble(argv[1]) : std::nullopt};
    const std::optional<double> el{argc == 3 ? parseDouble(argv[2]) : 0.0};
    if (!az || !el || argc > 3)
    {
      std::printf("usage: rate <az_dps> [el_dps]\n");
      return 1;
    }
    send(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = *az, .elDps = *el}}, "rate");
    return 0;
  }

  int cmdStop(int /*argc*/, char** /*argv*/)
  {
    send(core::StopManualIntent_t{}, "stop");
    return 0;
  }

  int cmdTrack(int argc, char** argv)
  {
    const std::optional<double> dps{argc >= 3 ? parseDouble(argv[1]) : std::nullopt};
    const std::optional<double> seconds{argc >= 3 ? parseDouble(argv[2]) : std::nullopt};
    const std::optional<double> step{argc == 4 ? parseDouble(argv[3]) : 1.0};
    if (!dps || !seconds || !step || argc > 4 || *seconds <= 0.0 || *step < 0.05)
    {
      std::printf("usage: track <az_dps> <seconds> [step_s >= 0.05]\n");
      return 1;
    }
    const auto count{static_cast<std::size_t>(std::floor(*seconds / *step)) + 1};
    // Leave room for a splice anchor and the point kept before it.
    if (count > MAX_TRACK_POINTS)
    {
      std::printf("at most %u points: lengthen step_s\n", static_cast<unsigned>(MAX_TRACK_POINTS));
      return 1;
    }
    const uint64_t t0Us{nowUs() + TRAJECTORY_LEAD_US};
    const double az0{m_azDeg.load()};
    const double el0{m_elDeg.load()};
    const auto stepUs{static_cast<uint64_t>(std::llround(*step * 1e6))};
    std::size_t sent{};
    while (sent < count)
    {
      core::TrajectoryAppendIntent_t batch{.id = TRAJECTORY_ID, .points = {}, .count = 0};
      while (batch.count < core::MAX_APPEND_POINTS && sent < count)
      {
        const uint64_t offsetUs{stepUs * sent};
        batch.points.at(batch.count) = {.tUs = t0Us + offsetUs,
                                        .azDeg = az0 + (*dps * static_cast<double>(offsetUs) / 1e6),
                                        .elDeg = el0};
        ++batch.count;
        ++sent;
      }
      if (!send(batch, "append"))
      {
        return 1;
      }
    }
    send(core::StartTrajectoryIntent_t{}, "start");
    return 0;
  }

  int cmdPoint(int argc, char** argv)
  {
    const std::optional<double> az{argc == 4 ? parseDouble(argv[1]) : std::nullopt};
    const std::optional<double> el{argc == 4 ? parseDouble(argv[2]) : std::nullopt};
    const std::optional<double> in{argc == 4 ? parseDouble(argv[3]) : std::nullopt};
    if (!az || !el || !in || *in <= 0.0)
    {
      std::printf("usage: point <az_deg> <el_deg> <in_s > 0>\n");
      return 1;
    }
    core::TrajectoryAppendIntent_t batch{.id = TRAJECTORY_ID, .points = {}, .count = 1};
    batch.points.at(0) = {.tUs = nowUs() + static_cast<uint64_t>(std::llround(*in * 1e6)),
                          .azDeg = *az,
                          .elDeg = *el};
    if (send(batch, "append"))
    {
      send(core::StartTrajectoryIntent_t{}, "start");
    }
    return 0;
  }

  int cmdAbort(int /*argc*/, char** /*argv*/)
  {
    send(core::AbortTrajectoryIntent_t{}, "abort");
    return 0;
  }

  int cmdClear(int /*argc*/, char** /*argv*/)
  {
    send(core::ClearFaultIntent_t{}, "clear");
    return 0;
  }

  int cmdFocus(int argc, char** argv)
  {
    const std::optional<double> deg{argc == 2 ? parseDouble(argv[1]) : std::nullopt};
    if (!deg)
    {
      std::printf("usage: focus <deg>\n");
      return 1;
    }
    send(core::FocusIntent_t{.move = {.kind = core::FocusMoveKind::GO_TO, .deg = *deg}}, "focus");
    return 0;
  }

  int cmdJog(int argc, char** argv)
  {
    const std::optional<double> deg{argc == 2 ? parseDouble(argv[1]) : std::nullopt};
    if (!deg)
    {
      std::printf("usage: jog <deg>\n");
      return 1;
    }
    send(core::FocusIntent_t{.move = {.kind = core::FocusMoveKind::JOG, .deg = *deg}}, "jog");
    return 0;
  }

  int cmdTube(int argc, char** argv)
  {
    const std::optional<double> deg{argc == 2 ? parseDouble(argv[1]) : std::nullopt};
    if (!deg)
    {
      std::printf("usage: tube <deg>\n");
      return 1;
    }
    m_imu.force(*deg);
    return 0;
  }

  int cmdImu(int argc, char** argv)
  {
    std::optional<ImuMode> mode{};
    if (argc == 2 && std::strcmp(argv[1], "ok") == 0)
    {
      mode = ImuMode::FORCED;
    }
    else if (argc == 2 && std::strcmp(argv[1], "bad") == 0)
    {
      mode = ImuMode::BAD;
    }
    else if (argc == 2 && std::strcmp(argv[1], "real") == 0)
    {
      mode = ImuMode::REAL;
    }
    if (!mode)
    {
      std::printf("usage: imu ok|bad|real\n");
      return 1;
    }
    m_imu.setMode(*mode);
    return 0;
  }

  int cmdLink(int argc, char** argv)
  {
    std::optional<LinkMode> mode{};
    if (argc == 2 && std::strcmp(argv[1], "auto") == 0)
    {
      mode = LinkMode::AUTO;
    }
    else if (argc == 2 && std::strcmp(argv[1], "up") == 0)
    {
      mode = LinkMode::UP;
    }
    else if (argc == 2 && std::strcmp(argv[1], "silent") == 0)
    {
      mode = LinkMode::SILENT;
    }
    else if (argc == 2 && std::strcmp(argv[1], "down") == 0)
    {
      mode = LinkMode::DOWN;
    }
    if (!mode)
    {
      std::printf("usage: link auto|up|silent|down\n");
      return 1;
    }
    m_linkMode.store(*mode);
    return 0;
  }

  int cmdGps(int argc, char** argv)
  {
    const bool on{argc == 2 && std::strcmp(argv[1], "on") == 0};
    const bool off{argc == 2 && std::strcmp(argv[1], "off") == 0};
    if (!on && !off)
    {
      std::printf("usage: gps on|off\n");
      return 1;
    }
    m_nmeaTee.setPrinting(on);
    return 0;
  }

  int cmdSample(int argc, char** argv)
  {
    const std::optional<uint32_t> count{argc >= 2 ? parseU32(argv[1]) : 1U};
    const std::optional<uint32_t> hz{argc == 3 ? parseU32(argv[2]) : 10U};
    if (!count || !hz || argc > 3 || *count < 1 || *count > 1000 || *hz < 1 || *hz > 50)
    {
      std::printf("usage: sample [count 1-1000] [hz 1-50]\n");
      return 1;
    }
    std::printf("sample,ax_g,ay_g,az_g,mx_ut,my_ut,mz_ut\n");
    TickType_t wake{xTaskGetTickCount()};
    for (uint32_t i{}; i < *count; ++i)
    {
      if (i > 0)
      {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / *hz));
      }
      const std::optional<core::ImuSample_t> sample{m_imuReader.read()};
      if (!sample)
      {
        std::printf("sample,none\n");
        continue;
      }
      const core::Vec3_t& accel{sample->accelG};
      std::printf("sample,%.3f,%.3f,%.3f,", accel.x, accel.y, accel.z);
      if (const std::optional<core::Vec3_t>& field{sample->magUT})
      {
        std::printf("%.2f,%.2f,%.2f\n", field->x, field->y, field->z);
      }
      else
      {
        std::printf(",,\n");
      }
    }
    return 0;
  }

  // --- Control (control task only) ---

  /// An axis's position for the next command: the shaped position while moving, else the
  /// measured angle.
  ///
  /// @param[in] snap the control loop's snapshot.
  /// @param[in] axis the axis's index.
  static double positionDeg(const core::ControlSnapshot_t& snap, std::size_t axis)
  {
    const std::optional<core::Setpoint_t>& setpoint{snap.shaped.at(axis).setpoint};
    return setpoint ? setpoint->positionDeg : snap.axes.at(axis).angleDeg;
  }

  /// An axis's last output pulse as text, empty while stopped.
  ///
  /// @param[in] axis the axis's snapshot.
  static std::array<char, 16> pulseText(const core::AxisSnapshot_t& axis)
  {
    std::array<char, 16> text{};
    if (axis.outputUs)
    {
      std::snprintf(text.data(), text.size(), "%u", static_cast<unsigned>(*axis.outputUs));
    }
    return text;
  }

  /// A permit as text: `off`, or the allowed directions (`+`, `-`, `+-`), or `0` for none.
  ///
  /// @param[in] permit the permit.
  static std::array<char, 4> permitText(const core::Permit_t& permit)
  {
    if (permit.outputsOff)
    {
      return {'o', 'f', 'f', '\0'};
    }
    std::array<char, 4> text{};
    std::size_t length{};
    if (permit.allowPositive)
    {
      text.at(length++) = '+';
    }
    if (permit.allowNegative)
    {
      text.at(length++) = '-';
    }
    if (length == 0)
    {
      text.at(0) = '0';
    }
    return text;
  }

  /// Queue one CSV row.
  ///
  /// @param[in] snap the control loop's snapshot.
  /// @param[in] tickUs how long the tick took, in µs.
  void postRow(const core::ControlSnapshot_t& snap, uint32_t tickUs)
  {
    const auto setpointText{[](const core::ShaperOutput_t& shaped)
                            {
                              std::array<char, 16> text{};
                              if (shaped.setpoint)
                              {
                                std::snprintf(text.data(), text.size(), "%.2f",
                                              shaped.setpoint->positionDeg);
                              }
                              return text;
                            }};
    const std::optional<core::Setpoint_t>& az{snap.shaped.at(AZ).setpoint};
    m_printer.post(
        "%llu,%s,%.2f,%s,%.2f,%s,%d,%.2f,%s,%s,%d,%d,%d,%s,%.2f,%d,%.2f,%s,%u,%lld,%u\n",
        static_cast<unsigned long long>(snap.nowUs / 1000), modeName(snap.supervisor.mode),
        snap.axes.at(AZ).angleDeg, setpointText(snap.shaped.at(AZ)).data(),
        az ? az->velocityDps : 0.0, pulseText(snap.axes.at(AZ)).data(),
        snap.axes.at(AZ).feedbackOk ? 1 : 0, snap.axes.at(EL).angleDeg,
        setpointText(snap.shaped.at(EL)).data(), pulseText(snap.axes.at(EL)).data(),
        snap.axes.at(EL).feedbackOk ? 1 : 0, m_elLow.active() ? 1 : 0, m_elHigh.active() ? 1 : 0,
        permitText(snap.supervisor.permits.at(EL)).data(), snap.imu.tubeElevationDeg,
        snap.imu.plausible ? 1 : 0, snap.axes.at(FOCUS).angleDeg,
        setpointText(snap.shaped.at(FOCUS)).data(), static_cast<unsigned>(snap.trajectory.buffered),
        static_cast<long long>(snap.trajectory.timeToEndUs / 1000), static_cast<unsigned>(tickUs));
  }

  bench::CsvPrinter m_printer{CSV_HEADER};               ///< Output.
  VirtualServo m_focusServo{AXIS_CONFIG.output};         ///< Simulated focus servo.
  esp32::Mpu6050 m_accel;                                ///< Accelerometer; `m_imuReader` only.
  esp32::Qmc5883p m_mag;                                 ///< Magnetometer; `m_imuReader` only.
  esp32::ImuReader m_imuReader;                          ///< The real IMU.
  BenchImu m_imu{m_imuReader};                           ///< The IMU the control loop reads.
  esp32::GpioDigitalInput m_elLow{EL_LOW_SWITCH_GPIO};   ///< Elevation low limit switch.
  esp32::GpioDigitalInput m_elHigh{EL_HIGH_SWITCH_GPIO}; ///< Elevation high limit switch.
  OpenSwitch m_open;                                     ///< The focus limit switches.
  core::ControlLoop m_loop;                              ///< The control loop; control task only.
  core::Telemetry m_telemetry;          ///< Telemetry pacing and assembly; network task only.
  core::CommandDispatcher m_dispatcher; ///< Network requests; network task only.
  esp32::UartByteStream m_gpsStream{GPS_RX_GPIO}; ///< The GPS receiver.
  NmeaTee m_nmeaTee{m_gpsStream, m_printer};      ///< Prints its lines on request.
  core::Gps m_gps;                                ///< The GPS fix; network task only.
  /// No `esp_log` hook here (the console owns the output), so this stays empty; the runtime
  /// forwards the state-change events below to a connected client.
  core::LogCapture m_logCapture;
  core::TickEventDetector m_tickEvents;       ///< Filled by `ticked`; control task only.
  core::NetworkEventDetector m_networkEvents; ///< Filled by the network task.
  core::LogForwarder m_forwarder;             ///< Log forwarding; network task only.
  /// The update session the runtime needs. No update can start: the control loop is given no
  /// update gate, so it refuses every `BeginUpdate`.
  esp32::EspFirmwareTarget m_firmware;
  runtime::OtaService m_ota{m_firmware};
  AbsentCamera m_camera;                          ///< Stands in for the camera.
  runtime::CameraRunner m_cameraRunner{m_camera}; ///< Steps `m_camera`; always idle.
  esp32::Runtime m_runtime;                       ///< Control, network, OTA and camera tasks.

  uint32_t m_nextTag{};                    ///< Last local tag offset used; console task only.
  uint64_t m_tickStartUs{};                ///< Start of the current tick; control task only.
  core::Mode m_lastMode{core::Mode::HOLD}; ///< Last mode printed; control task only.
  std::optional<core::FaultReason_t> m_lastFault; ///< Last fault printed; control task only.

  std::atomic<LinkMode> m_linkMode{LinkMode::AUTO}; ///< Link override from the console.
  std::atomic<double> m_azDeg{};                    ///< Az position for new commands.
  std::atomic<double> m_elDeg{};                    ///< El position for new commands.
};

} // namespace

/// ESP-IDF application entry point.
extern "C" void app_main()
{
  esp32::startNvs();
  static esp32::NvsSettingsStore settings;
  static core::ConfigStore config{DEFAULTS, settings};
  if (const auto& field{config.invalidField()})
  {
    std::printf("config: %s (%s), booting on defaults\n",
                core::sourceName(config.snapshot().source), field->data());
  }
  else
  {
    std::printf("config: %s\n", core::sourceName(config.snapshot().source));
  }
  static Bench app{bench::startServoDrivers(),
                   esp32::startI2cBus(bench::I2C_SDA_GPIO, bench::I2C_SCL_GPIO),
                   esp32::imuMountingFromConfig(), config};
  app.start();
  std::printf("Control-loop bench ready: az servo on GPIO %d/%d, el servo on GPIO %d/%d; "
              "focus virtual. Type 'help'.\n",
              bench::AZ_CONTROL_GPIO, bench::AZ_FEEDBACK_GPIO, bench::EL_CONTROL_GPIO,
              bench::EL_FEEDBACK_GPIO);
}
