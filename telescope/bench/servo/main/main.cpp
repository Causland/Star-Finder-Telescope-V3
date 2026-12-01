/// @file
/// Servo bench: drives one Feedback 360 through the real drivers, core::Shaper, and
/// core::Axis, takes commands on the serial console, and prints CSV. See ../README.md for the
/// checks.

#include "core/axis/axis.hpp"
#include "core/permit.hpp"
#include "core/setpoint/shaper.hpp"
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
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <optional>

namespace
{

/// GPIO wired to the servo's control line (white).
constexpr int CONTROL_GPIO{18};

/// GPIO wired to the servo's feedback line (yellow).
constexpr int FEEDBACK_GPIO{19};

/// Control loop period: 100 Hz.
constexpr TickType_t LOOP_PERIOD{pdMS_TO_TICKS(10)};

/// Control loop rate, for converting a stream rate to a tick divider.
constexpr uint32_t LOOP_HZ{100};

/// Bare servo shaft (gear ratio 1), datasheet calibration, bench-tuned PD gains and hold band.
constexpr core::AxisConfig_t AXIS_CONFIG{
    .feedback = {.dutyMin = 0.029,
                 .dutyMax = 0.971,
                 .periodMinUs = 950,
                 .periodMaxUs = 1250,
                 .staleTimeoutUs = 20'000,
                 .maxShaftSpeedDps = 900.0},
    .pid = {.kP = 0.01, .kD = 0.0005, .integralLimit = 0.2, .derivativeFilterUs = 20'000},
    // Measured on the bench servo: no motion from 1478 to 1534 µs; ≈ 45°/s just past the
    // deadband, rising ≈ 3.5°/s per µs (≈ 710°/s at the 220 µs offset).
    .output = {.centerUs = 1506,
               .deadbandUs = 30,
               .maxOffsetUs = 220,
               .minSpeedDps = 45.0,
               .maxSpeedDps = 710.0},
    .gearRatio = 1.0,
    .reversed = false,
    .holdBandDeg = 3.0,
};

/// Settle tolerance for the shaper, in shaft degrees: the default hold band.
constexpr core::ShaperConfig_t SHAPER_CONFIG{.settleToleranceDeg = 3.0};

/// Default shaper rate cap at the shaft, in °/s; well inside the servo's top speed.
constexpr double DEFAULT_RATE_DPS{90.0};

/// Default shaper acceleration cap at the shaft, in °/s².
constexpr double DEFAULT_ACCEL_DPS2{180.0};

/// Closed-loop moves on the bench are always allowed in both directions, within the caps.
///
/// @param[in] rateDps the rate cap, in °/s.
/// @param[in] accelDps2 the acceleration cap, in °/s².
///
/// @return the permit.
constexpr core::Permit_t movePermit(double rateDps, double accelDps2)
{
  return {.outputsOff = false,
          .allowPositive = true,
          .allowNegative = true,
          .maxRateDps = rateDps,
          .maxAccelDps2 = accelDps2};
}

/// One printed line.
using Line = std::array<char, 128>;

/// What the control loop is doing.
enum class Mode : uint8_t
{
  STOPPED, ///< No pulses.
  PULSE,   ///< Open loop: a fixed pulse width.
  SWEEP,   ///< Open loop: stepped pulse widths, reporting shaft speed per step.
  GOTO,    ///< Closed loop through core::Shaper and core::Axis to an angle.
  TRACK,   ///< Closed loop through core::Shaper and core::Axis to a target moving at a rate.
};

/// The latest command, written by the console task and read by the control loop.
struct Request_t
{
  Mode mode{Mode::STOPPED};                    ///< What to do.
  uint32_t pulseUs{};                          ///< PULSE: pulse width, in µs.
  double targetDeg{};                          ///< GOTO: target shaft angle, in degrees.
  double trackDps{};                           ///< TRACK: setpoint rate, in °/s.
  int32_t sweepFromUs{};                       ///< SWEEP: first pulse width, in µs.
  int32_t sweepToUs{};                         ///< SWEEP: last pulse width, in µs.
  int32_t sweepStepUs{};                       ///< SWEEP: step size, in µs (always positive).
  uint32_t sweepDwellMs{};                     ///< SWEEP: time at each step, in ms.
  core::PidConfig_t pid{AXIS_CONFIG.pid};      ///< Controller gains.
  double holdBandDeg{AXIS_CONFIG.holdBandDeg}; ///< Hold band, in degrees; 0 turns it off.
  double rateDps{DEFAULT_RATE_DPS};            ///< Shaper rate cap, in °/s.
  double accelDps2{DEFAULT_ACCEL_DPS2};        ///< Shaper acceleration cap, in °/s².
  uint32_t serial{}; ///< Bumped by every command, so the loop sees changes.
};

/// Parse a whole unsigned decimal number.
///
/// @param[in] text the text to parse.
///
/// @return the number, or `std::nullopt` if the text is not one.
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

/// Parse a whole decimal number with an optional fraction.
///
/// @param[in] text the text to parse.
///
/// @return the number, or `std::nullopt` if the text is not one.
std::optional<double> parseDouble(const char* text)
{
  char* end{};
  const double value{std::strtod(text, &end)};
  if (end == text || *end != '\0')
  {
    return std::nullopt;
  }
  return value;
}

/// The bench: drivers, one axis, a 100 Hz control loop, a printer, and console commands.
class Bench
{
public:
  Bench(esp32::McpwmPwmOutput& pwm, esp32::McpwmPulseCapture& capture)
      : m_pwm{pwm}, m_capture{capture}, m_axis{AXIS_CONFIG, capture, pwm}
  {
  }

  /// Start the printer and control tasks and the console. Returns once they run.
  void start()
  {
    m_lines = xQueueCreate(64, sizeof(Line));
    configASSERT(m_lines);
    xTaskCreate(&Bench::printerTask, "printer", 3072, this, 3, nullptr);
    xTaskCreatePinnedToCore(&Bench::controlTask, "control", 4096, this, 10, nullptr, 1);
    startConsole();
  }

private:
  // --- Console (runs in the console task) ---

  void startConsole()
  {
    esp_console_repl_t* repl{};
    esp_console_repl_config_t replConfig = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    replConfig.prompt = "bench>";
    esp_console_dev_uart_config_t uartConfig = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uartConfig, &replConfig, &repl));

    addCommand("stop", "Stop pulses (servo unpowered).", "", &Bench::cmdStop);
    addCommand("pulse", "Open loop: send a fixed pulse width.", "<us>", &Bench::cmdPulse);
    addCommand("sweep",
               "Open loop: step the pulse width and print shaft speed per step "
               "(e.g. sweep 1500 1720 10 1500).",
               "<from_us> <to_us> <step_us> <dwell_ms>", &Bench::cmdSweep);
    addCommand("goto", "Closed loop: drive the shaft to an angle since power-on.", "<deg>",
               &Bench::cmdGoto);
    addCommand("track", "Closed loop: move the setpoint from here at a constant rate.", "<dps>",
               &Bench::cmdTrack);
    addCommand("hold", "Set the hold band; 0 turns hold off.", "<deg>", &Bench::cmdHold);
    addCommand("caps", "Set the shaper's rate and acceleration caps.", "<dps> <dps2>",
               &Bench::cmdCaps);
    addCommand("gains", "Set PID gains (command per deg, per deg*s, per deg/s).", "<kp> <ki> <kd>",
               &Bench::cmdGains);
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

  /// Apply `change` to the request under the lock and mark it new.
  template <typename Change>
  void update(Change change)
  {
    const std::lock_guard<std::mutex> lock{m_mutex};
    change(m_request);
    ++m_request.serial;
  }

  int cmdStop(int /*argc*/, char** /*argv*/)
  {
    update([](Request_t& r) { r.mode = Mode::STOPPED; });
    return 0;
  }

  int cmdPulse(int argc, char** argv)
  {
    const std::optional<uint32_t> us{argc == 2 ? parseU32(argv[1]) : std::nullopt};
    if (!us || *us < 500 || *us > 2500)
    {
      std::printf("usage: pulse <us>, 500-2500\n");
      return 1;
    }
    update(
        [&](Request_t& r)
        {
          r.mode = Mode::PULSE;
          r.pulseUs = *us;
        });
    return 0;
  }

  int cmdSweep(int argc, char** argv)
  {
    if (argc != 5)
    {
      std::printf("usage: sweep <from_us> <to_us> <step_us> <dwell_ms>\n");
      return 1;
    }
    const std::optional<uint32_t> from{parseU32(argv[1])};
    const std::optional<uint32_t> to{parseU32(argv[2])};
    const std::optional<uint32_t> step{parseU32(argv[3])};
    const std::optional<uint32_t> dwell{parseU32(argv[4])};
    if (!from || !to || !step || !dwell || *from < 500 || *from > 2500 || *to < 500 || *to > 2500 ||
        *step == 0 || *dwell < 100)
    {
      std::printf("pulses 500-2500 us, step > 0, dwell >= 100 ms\n");
      return 1;
    }
    update(
        [&](Request_t& r)
        {
          r.mode = Mode::SWEEP;
          r.sweepFromUs = static_cast<int32_t>(*from);
          r.sweepToUs = static_cast<int32_t>(*to);
          r.sweepStepUs = static_cast<int32_t>(*step);
          r.sweepDwellMs = *dwell;
        });
    return 0;
  }

  int cmdGoto(int argc, char** argv)
  {
    const std::optional<double> deg{argc == 2 ? parseDouble(argv[1]) : std::nullopt};
    if (!deg)
    {
      std::printf("usage: goto <deg>\n");
      return 1;
    }
    update(
        [&](Request_t& r)
        {
          r.mode = Mode::GOTO;
          r.targetDeg = *deg;
        });
    return 0;
  }

  int cmdTrack(int argc, char** argv)
  {
    const std::optional<double> dps{argc == 2 ? parseDouble(argv[1]) : std::nullopt};
    if (!dps)
    {
      std::printf("usage: track <dps>\n");
      return 1;
    }
    update(
        [&](Request_t& r)
        {
          r.mode = Mode::TRACK;
          r.trackDps = *dps;
        });
    return 0;
  }

  int cmdHold(int argc, char** argv)
  {
    const std::optional<double> deg{argc == 2 ? parseDouble(argv[1]) : std::nullopt};
    if (!deg || *deg < 0.0)
    {
      std::printf("usage: hold <deg>, >= 0\n");
      return 1;
    }
    update([&](Request_t& r) { r.holdBandDeg = *deg; });
    return 0;
  }

  int cmdCaps(int argc, char** argv)
  {
    const std::optional<double> rate{argc == 3 ? parseDouble(argv[1]) : std::nullopt};
    const std::optional<double> accel{argc == 3 ? parseDouble(argv[2]) : std::nullopt};
    if (!rate || !accel || *rate <= 0.0 || *accel <= 0.0)
    {
      std::printf("usage: caps <dps> <dps2>, both > 0\n");
      return 1;
    }
    update(
        [&](Request_t& r)
        {
          r.rateDps = *rate;
          r.accelDps2 = *accel;
        });
    return 0;
  }

  int cmdGains(int argc, char** argv)
  {
    if (argc != 4)
    {
      std::printf("usage: gains <kp> <ki> <kd>\n");
      return 1;
    }
    const std::optional<double> kp{parseDouble(argv[1])};
    const std::optional<double> ki{parseDouble(argv[2])};
    const std::optional<double> kd{parseDouble(argv[3])};
    if (!kp || !ki || !kd)
    {
      std::printf("gains must be numbers\n");
      return 1;
    }
    update(
        [&](Request_t& r)
        {
          r.pid.kP = *kp;
          r.pid.kI = *ki;
          r.pid.kD = *kd;
        });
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
      "t_ms,high_us,period_us,duty,angle_deg,feedback_ok,epoch,setpoint_deg,pulse_us,"
      "shaped_dps,settled\n"};

  /// Format a line and queue it for the printer; drops it if the queue is full, so the
  /// control loop never waits on the UART.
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

  // --- Control loop (control task only; the only code that touches m_axis) ---

  static void controlTask(void* context) { static_cast<Bench*>(context)->controlLoop(); }

  void controlLoop()
  {
    TickType_t wake{xTaskGetTickCount()};
    uint32_t lastSerial{};
    uint32_t tick{};
    for (;;)
    {
      vTaskDelayUntil(&wake, LOOP_PERIOD);
      const auto nowUs{static_cast<uint64_t>(esp_timer_get_time())};

      Request_t request{};
      {
        const std::lock_guard<std::mutex> lock{m_mutex};
        request = m_request;
      }
      if (request.serial != lastSerial)
      {
        lastSerial = request.serial;
        core::AxisConfig_t config{AXIS_CONFIG};
        config.pid = request.pid;
        config.holdBandDeg = request.holdBandDeg;
        m_axis.apply(config);
        // Stop and reset the controller and shaper between commands; the new mode starts
        // clean, and the shaper restarts from the measured angle.
        (void)m_axis.actuate(nowUs, std::nullopt, core::Permit_t{});
        (void)m_shaper.shape(nowUs, std::nullopt, core::Permit_t{}, 0.0);
        m_sweep = SweepState_t{.stepStartUs = nowUs};
        m_track.reset();
        m_commandUs = nowUs;
        m_settledReported = false;
      }

      core::AxisSnapshot_t snap{m_axis.measure(nowUs)};
      const core::Permit_t permit{movePermit(request.rateDps, request.accelDps2)};
      std::optional<uint32_t> pulseUs{};
      core::ShaperOutput_t shaped{};
      switch (request.mode)
      {
      case Mode::STOPPED:
        snap = m_axis.actuate(nowUs, std::nullopt, core::Permit_t{});
        break;
      case Mode::PULSE:
        m_pwm.setPulseUs(request.pulseUs);
        pulseUs = request.pulseUs;
        break;
      case Mode::SWEEP:
        pulseUs = sweepStep(nowUs, snap, request);
        break;
      case Mode::GOTO:
        shaped = m_shaper.shape(nowUs, request.targetDeg, permit, snap.angleDeg);
        snap = m_axis.actuate(nowUs, shaped.setpoint, permit);
        pulseUs = snap.outputUs;
        break;
      case Mode::TRACK:
      {
        if (!m_track)
        {
          m_track = TrackStart_t{.atUs = nowUs, .angleDeg = snap.angleDeg};
        }
        const double targetDeg{
            m_track->angleDeg +
            (request.trackDps * static_cast<double>(nowUs - m_track->atUs) / 1e6)};
        shaped = m_shaper.shape(nowUs, targetDeg, permit, snap.angleDeg);
        snap = m_axis.actuate(nowUs, shaped.setpoint, permit);
        pulseUs = snap.outputUs;
        break;
      }
      }

      if (shaped.settled && !m_settledReported)
      {
        m_settledReported = true;
        post("settled,%llu\n", static_cast<unsigned long long>((nowUs - m_commandUs) / 1000));
      }

      ++tick;
      const uint32_t every{m_streamEveryTicks.load()};
      if ((every > 0 && tick % every == 0) || m_statusRequested.exchange(false))
      {
        postRow(nowUs, snap, shaped, pulseUs);
      }
    }
  }

  /// Where the current track began.
  struct TrackStart_t
  {
    uint64_t atUs{};   ///< When the track began.
    double angleDeg{}; ///< Shaft angle when it began, in degrees.
  };

  /// Progress through the current sweep.
  struct SweepState_t
  {
    uint32_t step{};           ///< Index of the current step.
    uint64_t stepStartUs{};    ///< When the current step began.
    bool measuring{};          ///< True once the speed measurement window has opened.
    uint64_t measureStartUs{}; ///< Start of the measurement window.
    double measureStartDeg{};  ///< Angle at the start of the window.
    bool feedbackLost{};       ///< True if feedback was not ok during the window.
  };

  /// Run one tick of a sweep: hold the step's pulse, and at the end of each step print
  /// its average shaft speed over the last three quarters (the first quarter lets the
  /// servo reach speed).
  ///
  /// @return the pulse width sent, or none once the sweep has finished.
  std::optional<uint32_t> sweepStep(uint64_t nowUs, const core::AxisSnapshot_t& snap,
                                    const Request_t& request)
  {
    const int32_t direction{request.sweepToUs >= request.sweepFromUs ? 1 : -1};
    const int32_t pulse{request.sweepFromUs +
                        (direction * request.sweepStepUs * static_cast<int32_t>(m_sweep.step))};
    if ((direction > 0 && pulse > request.sweepToUs) ||
        (direction < 0 && pulse < request.sweepToUs))
    {
      post("sweep,done\n");
      update(
          [&](Request_t& r)
          {
            if (r.serial == request.serial)
            {
              r.mode = Mode::STOPPED;
            }
          });
      m_pwm.stop();
      return std::nullopt;
    }

    m_pwm.setPulseUs(static_cast<uint32_t>(pulse));
    const uint64_t dwellUs{request.sweepDwellMs * 1000ULL};
    const uint64_t elapsedUs{nowUs - m_sweep.stepStartUs};
    if (!m_sweep.measuring && elapsedUs >= dwellUs / 4)
    {
      m_sweep.measuring = true;
      m_sweep.measureStartUs = nowUs;
      m_sweep.measureStartDeg = snap.angleDeg;
      m_sweep.feedbackLost = false;
    }
    if (m_sweep.measuring && !snap.feedbackOk)
    {
      m_sweep.feedbackLost = true;
    }
    if (elapsedUs >= dwellUs)
    {
      const double seconds{static_cast<double>(nowUs - m_sweep.measureStartUs) / 1e6};
      const double speedDps{(snap.angleDeg - m_sweep.measureStartDeg) / seconds};
      post("sweep,%d,%.1f,%s\n", static_cast<int>(pulse), speedDps,
           m_sweep.feedbackLost ? "feedback_lost" : "ok");
      m_sweep = SweepState_t{.step = m_sweep.step + 1, .stepStartUs = nowUs};
    }
    return static_cast<uint32_t>(pulse);
  }

  /// Queue one CSV row.
  void postRow(uint64_t nowUs, const core::AxisSnapshot_t& snap, const core::ShaperOutput_t& shaped,
               std::optional<uint32_t> pulseUs)
  {
    const std::optional<core::PulseSample_t> sample{m_capture.latest()};
    const uint32_t high{sample ? sample->highUs : 0};
    const uint32_t period{sample ? sample->periodUs : 0};
    const double duty{period > 0 ? static_cast<double>(high) / period : 0.0};
    std::array<char, 16> setpoint{};
    std::array<char, 16> pulse{};
    if (shaped.setpoint)
    {
      std::snprintf(setpoint.data(), setpoint.size(), "%.2f", shaped.setpoint->positionDeg);
    }
    if (pulseUs)
    {
      std::snprintf(pulse.data(), pulse.size(), "%u", static_cast<unsigned>(*pulseUs));
    }
    post("%llu,%u,%u,%.4f,%.2f,%d,%u,%s,%s,%.2f,%d\n",
         static_cast<unsigned long long>(nowUs / 1000), static_cast<unsigned>(high),
         static_cast<unsigned>(period), duty, snap.angleDeg, snap.feedbackOk ? 1 : 0,
         static_cast<unsigned>(snap.epoch), setpoint.data(), pulse.data(),
         shaped.setpoint ? shaped.setpoint->velocityDps : 0.0, shaped.settled ? 1 : 0);
  }

  esp32::McpwmPwmOutput& m_pwm;         ///< The servo's control line.
  esp32::McpwmPulseCapture& m_capture;  ///< The servo's feedback line.
  core::Axis m_axis;                    ///< The axis under test; control task only.
  core::Shaper m_shaper{SHAPER_CONFIG}; ///< Shapes goto/track targets; control task only.

  std::mutex m_mutex;  ///< Guards m_request.
  Request_t m_request; ///< Latest command.

  std::atomic<uint32_t> m_streamEveryTicks{}; ///< Print a row every N ticks; 0 is off.
  std::atomic<bool> m_statusRequested{};      ///< Print one row on the next tick.
  std::atomic<uint32_t> m_dropped{};          ///< Lines dropped since the last report.
  QueueHandle_t m_lines{};                    ///< Lines waiting for the printer.

  SweepState_t m_sweep;                ///< Sweep progress; control task only.
  std::optional<TrackStart_t> m_track; ///< Track start, once set; control task only.
  uint64_t m_commandUs{};              ///< When the current command began; control task only.
  bool m_settledReported{};            ///< "settled" printed for this command; control task only.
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
  std::printf("Servo bench ready: control GPIO %d, feedback GPIO %d. Type 'help'.\n", CONTROL_GPIO,
              FEEDBACK_GPIO);
}
