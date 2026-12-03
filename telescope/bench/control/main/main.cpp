/// @file
/// Control-loop bench: runs core::ControlLoop at 100 Hz on the ESP32. Azimuth is a real
/// Feedback 360 through the firmware's drivers; elevation and focus are virtual servos, so
/// the supervisor sees healthy feedback on every axis. Commands on the serial console become
/// intents; results, mode changes, and CSV rows are printed. See ../README.md.

#include "core/axis/axis.hpp"
#include "core/axis_id.hpp"
#include "core/control/control_loop.hpp"
#include "core/hw/digital_input.hpp"
#include "core/hw/pulse_capture.hpp"
#include "core/hw/pwm_output.hpp"
#include "core/link_state.hpp"
#include "core/reject_reason.hpp"
#include "core/setpoint/focus_control.hpp"
#include "core/setpoint/manual_control.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/trajectory/trajectory_executor.hpp"
#include "esp32/mcpwm_pulse_capture.hpp"
#include "esp32/mcpwm_pwm_output.hpp"

#include <driver/mcpwm_cap.h>
#include <esp_console.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <span>
#include <type_traits>

namespace
{

/// GPIO wired to the azimuth servo's control line (white).
constexpr int CONTROL_GPIO{18};

/// GPIO wired to the azimuth servo's feedback line (yellow).
constexpr int FEEDBACK_GPIO{19};

/// Control loop period: 100 Hz.
constexpr TickType_t LOOP_PERIOD{pdMS_TO_TICKS(10)};

/// Control loop rate, for converting a stream rate to a tick divider.
constexpr uint32_t LOOP_HZ{100};

/// Feedback 360 duty at the start and end of a turn (datasheet), and its period.
constexpr double DUTY_MAX{0.971};
constexpr double DUTY_MIN{0.029};
constexpr uint32_t FEEDBACK_PERIOD_US{1100};

/// Axis configuration measured on the servo bench (bench/servo/README.md): bare shaft
/// (gear ratio 1), datasheet calibration, PD gains, speed curve, and 3° hold band. The
/// virtual servos use the same speed curve, so all three axes share it.
constexpr core::AxisConfig_t AXIS_CONFIG{
    .feedback = {.dutyMin = DUTY_MIN,
                 .dutyMax = DUTY_MAX,
                 .periodMinUs = 950,
                 .periodMaxUs = 1250,
                 .staleTimeoutUs = 20'000,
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

/// Settle tolerance: the hold band.
constexpr core::ShaperConfig_t SHAPER_CONFIG{.settleToleranceDeg = 3.0};

/// Bench configuration. Caps are shaft degrees: az as the servo bench default; el and
/// focus slower, so they are easy to tell apart in the CSV.
constexpr core::ControlLoopConfig_t CONFIG{
    .supervisor = {.horizonLimitDeg = 10.0,
                   .horizonHysteresisDeg = 2.0,
                   .caps = {{{.maxRateDps = 90.0, .maxAccelDps2 = 180.0},
                             {.maxRateDps = 30.0, .maxAccelDps2 = 60.0},
                             {.maxRateDps = 30.0, .maxAccelDps2 = 60.0}}},
                   .imuImplausibleTimeoutUs = 500'000,
                   .settleTimeoutUs = 5'000'000},
    .axes = {AXIS_CONFIG, AXIS_CONFIG, AXIS_CONFIG},
    .shapers = {SHAPER_CONFIG, SHAPER_CONFIG, SHAPER_CONFIG},
};

/// Start of a `track` or `point` trajectory after the command, in µs: time for the
/// uploads to land and for the axes to slew to the first point.
constexpr uint64_t TRAJECTORY_LEAD_US{2'000'000};

/// Trajectory id the bench uses: a later `track` while one runs splices into it (D26).
constexpr uint32_t TRAJECTORY_ID{1};

/// Console-to-control intents waiting; holds a full 250-point upload plus its start.
constexpr UBaseType_t INTENT_FIFO_DEPTH{16};

constexpr std::size_t AZ{core::index(core::AxisId::AZ)};
constexpr std::size_t EL{core::index(core::AxisId::EL)};
constexpr std::size_t FOCUS{core::index(core::AxisId::FOCUS)};

// Intents cross between tasks through a FreeRTOS queue, which copies bytes.
static_assert(std::is_trivially_copyable_v<core::Intent_t>);

/// One printed line.
using Line = std::array<char, 160>;

/// The telescope clock.
///
/// @return µs since boot.
uint64_t nowUs()
{
  return static_cast<uint64_t>(esp_timer_get_time());
}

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
    const double wrappedDeg{std::fmod(std::fmod(m_shaftDeg, 360.0) + 360.0, 360.0)};
    const double duty{DUTY_MAX - ((wrappedDeg / 360.0) * (DUTY_MAX - DUTY_MIN))};
    return core::PulseSample_t{.highUs =
                                   static_cast<uint32_t>(std::lround(duty * FEEDBACK_PERIOD_US)),
                               .periodUs = FEEDBACK_PERIOD_US,
                               .atUs = atUs};
  }

private:
  /// Move the shaft at the current pulse's speed up to `atUs`.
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

/// A limit switch that is never pressed: none are wired on the bench.
class OpenSwitch final : public core::DigitalInput
{
public:
  [[nodiscard]] bool active() override { return false; }
};

/// Parse a whole unsigned decimal number.
std::optional<uint32_t> parseU32(const char* text)
{
  char* end{};
  const unsigned long value{std::strtoul(text, &end, 10)};
  if (end == text || *end != '\0' || value > UINT32_MAX)
  {
    return std::nullopt;
  }
  return static_cast<uint32_t>(value);
}

/// Parse a decimal number with an optional fraction.
std::optional<double> parseDouble(const char* text)
{
  char* end{};
  const double value{std::strtod(text, &end)};
  if (end == text || *end != '\0' || !std::isfinite(value))
  {
    return std::nullopt;
  }
  return value;
}

/// Name of a mode, for printing.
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
  }
  return "?";
}

/// The bench: drivers, virtual servos, the control loop on a 100 Hz task, a printer, and
/// console commands.
class Bench
{
public:
  Bench(esp32::McpwmPwmOutput& pwm, esp32::McpwmPulseCapture& capture)
      : m_loop{CONFIG,
               {.az = {.capture = capture, .pwm = pwm},
                .el = {.capture = m_elServo, .pwm = m_elServo},
                .focus = {.capture = m_focusServo, .pwm = m_focusServo},
                .elLow = m_open,
                .elHigh = m_open,
                .focusLow = m_open,
                .focusHigh = m_open}}
  {
  }

  /// Start the printer and control tasks and the console. Returns once they run.
  void start()
  {
    m_lines = xQueueCreate(64, sizeof(Line));
    m_intents = xQueueCreate(INTENT_FIFO_DEPTH, sizeof(core::Intent_t));
    configASSERT(m_lines && m_intents);
    xTaskCreate(&Bench::printerTask, "printer", 3072, this, 3, nullptr);
    xTaskCreatePinnedToCore(&Bench::controlTask, "control", 8192, this, 10, nullptr, 1);
    startConsole();
  }

private:
  // --- Console (runs in the console task) ---

  void startConsole()
  {
    esp_console_repl_t* repl{};
    esp_console_repl_config_t replConfig = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    replConfig.prompt = "control>";
    esp_console_dev_uart_config_t uartConfig = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uartConfig, &replConfig, &repl));

    addCommand("goto", "Manual go-to: az and el axis angles (el defaults to its current angle).",
               "<az_deg> [el_deg]", &Bench::cmdGoto);
    addCommand("rate", "Manual rate move.", "<az_dps> [el_dps]", &Bench::cmdRate);
    addCommand("stop", "StopManual: Manual -> Hold.", "", &Bench::cmdStop);
    addCommand("track",
               "Upload a trajectory from here: az at a rate, points every step, starting in 2 s; "
               "then start it. While one runs, this splices a new future into it.",
               "<az_dps> <seconds> [step_s]", &Bench::cmdTrack);
    addCommand("point", "Upload a one-point trajectory (a go-to) reached in <in_s>, and start it.",
               "<az_deg> <el_deg> <in_s>", &Bench::cmdPoint);
    addCommand("abort", "AbortTrajectory: Trajectory -> Hold.", "", &Bench::cmdAbort);
    addCommand("clear", "ClearFault: Fault -> Hold.", "", &Bench::cmdClear);
    addCommand("focus", "Focus go-to (virtual focus axis).", "<deg>", &Bench::cmdFocus);
    addCommand("jog", "Focus jog from the measured focus angle.", "<deg>", &Bench::cmdJog);
    addCommand("tube", "Set the tube elevation the IMU would report (horizon at 10).", "<deg>",
               &Bench::cmdTube);
    addCommand("imu", "Make the IMU plausible or not.", "ok|bad", &Bench::cmdImu);
    addCommand("link", "Set the link state the supervisor sees.", "up|silent|down",
               &Bench::cmdLink);
    addCommand("stream", "Print CSV rows at a rate; 0 turns it off.", "<hz 0-100>",
               &Bench::cmdStream);
    addCommand("status", "Print the CSV header and one row now.", "", &Bench::cmdStatus);
    ESP_ERROR_CHECK(esp_console_register_help_command());
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
  }

  using Handler = int (Bench::*)(int argc, char** argv);

  void addCommand(const char* name, const char* help, const char* hint, Handler handler)
  {
    // One small allocation per command at startup: the console keeps the context pointer.
    auto* binding{new Binding{this, handler}};
    esp_console_cmd_t cmd{};
    cmd.command = name;
    cmd.help = help;
    cmd.hint = hint;
    cmd.func_w_context = &Bench::dispatch;
    cmd.context = binding;
    ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
  }

  /// A command handler bound to this bench.
  struct Binding
  {
    Bench* bench;
    Handler handler;
  };

  static int dispatch(void* context, int argc, char** argv)
  {
    const auto* binding{static_cast<const Binding*>(context)};
    return (binding->bench->*binding->handler)(argc, argv);
  }

  /// Hand an intent to the control task under a new tag, and print the tag.
  ///
  /// @return false if the FIFO stayed full.
  bool send(const core::IntentBody& body, const char* what)
  {
    m_scratch = {.tag = ++m_nextTag, .body = body};
    if (xQueueSend(m_intents, &m_scratch, pdMS_TO_TICKS(100)) != pdTRUE)
    {
      std::printf("busy: %s not sent\n", what);
      return false;
    }
    std::printf("sent,%u,%s\n", static_cast<unsigned>(m_scratch.tag), what);
    return true;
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
    if (count > core::TRAJECTORY_CAPACITY - 6)
    {
      std::printf("at most %u points: lengthen step_s\n",
                  static_cast<unsigned>(core::TRAJECTORY_CAPACITY - 6));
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
    m_tubeDeg.store(*deg);
    return 0;
  }

  int cmdImu(int argc, char** argv)
  {
    if (argc != 2 || (std::strcmp(argv[1], "ok") != 0 && std::strcmp(argv[1], "bad") != 0))
    {
      std::printf("usage: imu ok|bad\n");
      return 1;
    }
    m_imuOk.store(std::strcmp(argv[1], "ok") == 0);
    return 0;
  }

  int cmdLink(int argc, char** argv)
  {
    std::optional<core::LinkState> state{};
    if (argc == 2 && std::strcmp(argv[1], "up") == 0)
    {
      state = core::LinkState::CONNECTED;
    }
    else if (argc == 2 && std::strcmp(argv[1], "silent") == 0)
    {
      state = core::LinkState::SILENT;
    }
    else if (argc == 2 && std::strcmp(argv[1], "down") == 0)
    {
      state = core::LinkState::DISCONNECTED;
    }
    if (!state)
    {
      std::printf("usage: link up|silent|down\n");
      return 1;
    }
    m_link.store(*state);
    return 0;
  }

  int cmdStream(int argc, char** argv)
  {
    const std::optional<uint32_t> hz{argc == 2 ? parseU32(argv[1]) : std::nullopt};
    if (!hz || *hz > LOOP_HZ)
    {
      std::printf("usage: stream <hz>, 0-%u\n", static_cast<unsigned>(LOOP_HZ));
      return 1;
    }
    if (*hz > 0)
    {
      post("%s", CSV_HEADER);
    }
    m_streamEveryTicks.store(*hz == 0 ? 0 : LOOP_HZ / *hz);
    return 0;
  }

  int cmdStatus(int /*argc*/, char** /*argv*/)
  {
    post("%s", CSV_HEADER);
    m_statusRequested.store(true);
    return 0;
  }

  // --- Output (any task) ---

  static constexpr const char* CSV_HEADER{
      "t_ms,mode,az_deg,az_sp,az_dps,az_pulse,az_ok,el_deg,el_sp,focus_deg,focus_sp,"
      "buffered,to_end_ms,tick_us\n"};

  /// Format a line and queue it for the printer; drops it if the queue is full, so the
  /// control task never waits on the UART.
  void post(const char* format, ...) __attribute__((format(printf, 2, 3)))
  {
    Line line{};
    va_list args;
    va_start(args, format);
    std::vsnprintf(line.data(), line.size(), format, args);
    va_end(args);
    if (xQueueSend(m_lines, &line, 0) != pdTRUE)
    {
      m_dropped.fetch_add(1);
    }
  }

  static void printerTask(void* context)
  {
    auto* bench{static_cast<Bench*>(context)};
    Line line{};
    for (;;)
    {
      if (xQueueReceive(bench->m_lines, &line, portMAX_DELAY) == pdTRUE)
      {
        std::fputs(line.data(), stdout);
      }
      if (const uint32_t dropped{bench->m_dropped.exchange(0)}; dropped > 0)
      {
        std::printf("# %u lines dropped\n", static_cast<unsigned>(dropped));
      }
    }
  }

  // --- Control (control task only; the only code that touches m_loop) ---

  static void controlTask(void* context) { static_cast<Bench*>(context)->controlLoop(); }

  void controlLoop()
  {
    TickType_t wake{xTaskGetTickCount()};
    uint32_t tick{};
    for (;;)
    {
      if (xTaskDelayUntil(&wake, LOOP_PERIOD) == pdFALSE)
      {
        m_loop.noteOverrun();
      }
      const uint64_t now{nowUs()};

      // Move waiting intents into the loop's queue; one that does not fit waits a tick.
      while (m_holding || xQueueReceive(m_intents, &m_pending, 0) == pdTRUE)
      {
        m_holding = !m_loop.submit(m_pending);
        if (m_holding)
        {
          break;
        }
      }

      const core::TickInputs_t inputs{.link = m_link.load(),
                                      .otaFailed = false,
                                      .tubeElevationDeg = m_tubeDeg.load(),
                                      .imuPlausible = m_imuOk.load()};
      const std::span<const core::IntentResult_t> results{m_loop.tick(now, inputs)};
      const auto tickUs{static_cast<uint32_t>(nowUs() - now)};
      const core::ControlSnapshot_t& snap{m_loop.snapshot()};

      for (const core::IntentResult_t& result : results)
      {
        post("result,%u,%s\n", static_cast<unsigned>(result.tag),
             result.result ? "ok" : reasonName(result.result.error()));
      }
      if (snap.supervisor.mode != m_lastMode || snap.supervisor.faultReason != m_lastFault)
      {
        m_lastMode = snap.supervisor.mode;
        m_lastFault = snap.supervisor.faultReason;
        post("mode,%s,%s\n", modeName(m_lastMode), faultName(m_lastFault));
      }
      m_azDeg.store(positionDeg(snap, AZ));
      m_elDeg.store(positionDeg(snap, EL));

      ++tick;
      const uint32_t every{m_streamEveryTicks.load()};
      if ((every > 0 && tick % every == 0) || m_statusRequested.exchange(false))
      {
        postRow(snap, tickUs);
      }
    }
  }

  /// An axis's position for the next command: the shaped position while moving, else the
  /// measured angle.
  static double positionDeg(const core::ControlSnapshot_t& snap, std::size_t axis)
  {
    const std::optional<core::Setpoint_t>& setpoint{snap.shaped.at(axis).setpoint};
    return setpoint ? setpoint->positionDeg : snap.axes.at(axis).angleDeg;
  }

  /// Queue one CSV row.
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
    std::array<char, 16> pulse{};
    if (snap.axes.at(AZ).outputUs)
    {
      std::snprintf(pulse.data(), pulse.size(), "%u",
                    static_cast<unsigned>(*snap.axes.at(AZ).outputUs));
    }
    const std::optional<core::Setpoint_t>& az{snap.shaped.at(AZ).setpoint};
    post("%llu,%s,%.2f,%s,%.2f,%s,%d,%.2f,%s,%.2f,%s,%u,%lld,%u\n",
         static_cast<unsigned long long>(snap.nowUs / 1000), modeName(snap.supervisor.mode),
         snap.axes.at(AZ).angleDeg, setpointText(snap.shaped.at(AZ)).data(),
         az ? az->velocityDps : 0.0, pulse.data(), snap.axes.at(AZ).feedbackOk ? 1 : 0,
         snap.axes.at(EL).angleDeg, setpointText(snap.shaped.at(EL)).data(),
         snap.axes.at(FOCUS).angleDeg, setpointText(snap.shaped.at(FOCUS)).data(),
         static_cast<unsigned>(snap.trajectory.buffered),
         static_cast<long long>(snap.trajectory.timeToEndUs / 1000), static_cast<unsigned>(tickUs));
  }

  VirtualServo m_elServo{AXIS_CONFIG.output};    ///< Simulated elevation servo.
  VirtualServo m_focusServo{AXIS_CONFIG.output}; ///< Simulated focus servo.
  OpenSwitch m_open;                             ///< Every limit switch.
  core::ControlLoop m_loop;                      ///< The control loop; control task only.

  QueueHandle_t m_intents{};               ///< Intents from the console to the control task.
  core::Intent_t m_scratch;                ///< Console task's intent being sent.
  uint32_t m_nextTag{};                    ///< Last tag used; console task only.
  core::Intent_t m_pending;                ///< Control task's intent being moved into the loop.
  bool m_holding{};                        ///< `m_pending` did not fit the loop's queue yet.
  core::Mode m_lastMode{core::Mode::HOLD}; ///< Last mode printed.
  std::optional<core::FaultReason_t> m_lastFault; ///< Last fault printed.

  std::atomic<core::LinkState> m_link{core::LinkState::CONNECTED}; ///< Link the supervisor sees.
  std::atomic<double> m_tubeDeg{45.0}; ///< Tube elevation the IMU reports, in degrees.
  std::atomic<bool> m_imuOk{true};     ///< IMU plausible.
  std::atomic<double> m_azDeg{};       ///< Az position for new commands.
  std::atomic<double> m_elDeg{};       ///< El position for new commands.

  std::atomic<uint32_t> m_streamEveryTicks{}; ///< Print a row every N ticks; 0 is off.
  std::atomic<bool> m_statusRequested{};      ///< Print one row on the next tick.
  std::atomic<uint32_t> m_dropped{};          ///< Lines dropped since the last report.
  QueueHandle_t m_lines{};                    ///< Lines waiting for the printer.
};

} // namespace

/// ESP-IDF application entry point.
extern "C" void app_main()
{
  // Drivers and the bench live for the whole program.
  static esp32::McpwmPwmOutput pwm{CONTROL_GPIO, 0};
  ESP_ERROR_CHECK(pwm.init());

  mcpwm_cap_timer_handle_t captureTimer{};
  mcpwm_capture_timer_config_t timerConfig{};
  timerConfig.group_id = 0;
  timerConfig.clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
  ESP_ERROR_CHECK(mcpwm_new_capture_timer(&timerConfig, &captureTimer));
  static esp32::McpwmPulseCapture capture{FEEDBACK_GPIO, captureTimer};
  ESP_ERROR_CHECK(capture.init());
  ESP_ERROR_CHECK(mcpwm_capture_timer_enable(captureTimer));
  ESP_ERROR_CHECK(mcpwm_capture_timer_start(captureTimer));

  static Bench bench{pwm, capture};
  bench.start();
  std::printf("Control-loop bench ready: az servo on GPIO %d/%d; el and focus virtual. "
              "Type 'help'.\n",
              CONTROL_GPIO, FEEDBACK_GPIO);
}
