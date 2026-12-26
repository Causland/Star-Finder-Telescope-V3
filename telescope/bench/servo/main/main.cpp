/// @file
/// Servo bench: drives one Feedback 360 through the real drivers, core::Shaper, and
/// core::Axis, takes commands on the serial console, and prints CSV. See ../README.md for the
/// checks.

#include "bench/bench.hpp"
#include "bench/console.hpp"
#include "bench/csv_printer.hpp"
#include "core/axis/axis.hpp"
#include "core/permit.hpp"
#include "core/setpoint/shaper.hpp"
#include "esp32/mcpwm_pulse_capture.hpp"
#include "esp32/mcpwm_pwm_output.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <array>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <optional>

namespace
{

using bench::AXIS_CONFIG;
using bench::LOOP_PERIOD;
using bench::parseDouble;
using bench::parseU32;
using bench::SHAPER_CONFIG;

/// Default shaper rate cap at the shaft, in °/s; well inside the servo's top speed.
constexpr double DEFAULT_RATE_DPS{90.0};

/// Default shaper acceleration cap at the shaft, in °/s².
constexpr double DEFAULT_ACCEL_DPS2{180.0};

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
  core::AxisCaps_t caps{.maxRateDps = DEFAULT_RATE_DPS,
                        .maxAccelDps2 = DEFAULT_ACCEL_DPS2}; ///< Shaper caps.
  uint32_t serial{}; ///< Bumped by every command, so the loop sees changes.
};

/// Console prompt.
constexpr const char* PROMPT{"bench>"};

/// CSV columns.
constexpr const char* CSV_HEADER{
    "t_ms,high_us,period_us,duty,angle_deg,feedback_ok,epoch,setpoint_deg,pulse_us,"
    "shaped_dps,settled\n"};

/// The bench: drivers, one axis, a 100 Hz control loop, a printer, and console commands.
class Bench
{
public:
  explicit Bench(const bench::ServoDrivers& drivers)
      : m_pwm{drivers.pwm}, m_capture{drivers.capture},
        m_axis{AXIS_CONFIG, drivers.capture, drivers.pwm}
  {
  }

  /// Start the printer and control tasks and the console. Returns once they run.
  void start()
  {
    m_printer.start();
    xTaskCreatePinnedToCore(&Bench::controlTask, "control", 4096, this, 10, nullptr, 1);
    startConsole();
  }

private:
  // --- Console (runs in the console task) ---

  void startConsole()
  {
    bench::Console console{PROMPT};
    console.add(*this, "stop", "Stop pulses (servo unpowered).", "", &Bench::cmdStop);
    console.add(*this, "pulse", "Open loop: send a fixed pulse width.", "<us>", &Bench::cmdPulse);
    console.add(*this, "sweep",
                "Open loop: step the pulse width and print shaft speed per step "
                "(e.g. sweep 1500 1720 10 1500).",
                "<from_us> <to_us> <step_us> <dwell_ms>", &Bench::cmdSweep);
    console.add(*this, "goto", "Closed loop: drive the shaft to an angle since power-on.", "<deg>",
                &Bench::cmdGoto);
    console.add(*this, "track", "Closed loop: move the setpoint from here at a constant rate.",
                "<dps>", &Bench::cmdTrack);
    console.add(*this, "hold", "Set the hold band; 0 turns hold off.", "<deg>", &Bench::cmdHold);
    console.add(*this, "caps", "Set the shaper's rate and acceleration caps.", "<dps> <dps2>",
                &Bench::cmdCaps);
    console.add(*this, "gains", "Set PID gains (command per deg, per deg*s, per deg/s).",
                "<kp> <ki> <kd>", &Bench::cmdGains);
    m_printer.addCommands(console);
    console.start();
  }

  /// Apply `change` to the request under the lock and mark it new.
  ///
  /// @param[in] change called with the request, a `Request_t&`, to edit it.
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
    update([&](Request_t& r) { r.caps = {.maxRateDps = *rate, .maxAccelDps2 = *accel}; });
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

  // --- Output (any task) ---

  // --- Control loop (control task only; the only code that touches m_axis) ---

  static void controlTask(void* context) { static_cast<Bench*>(context)->controlLoop(); }

  void controlLoop()
  {
    TickType_t wake{xTaskGetTickCount()};
    uint32_t lastSerial{};
    for (;;)
    {
      vTaskDelayUntil(&wake, LOOP_PERIOD);
      const uint64_t nowUs{bench::nowUs()};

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
      const core::Permit_t permit{core::movePermit(request.caps)};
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
        m_printer.post("settled,%llu\n",
                       static_cast<unsigned long long>((nowUs - m_commandUs) / 1000));
      }

      if (m_printer.rowDue())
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
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] snap the axis's snapshot.
  /// @param[in] request the request that started the sweep.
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
      m_printer.post("sweep,done\n");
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
      m_printer.post("sweep,%d,%.1f,%s\n", static_cast<int>(pulse), speedDps,
                     m_sweep.feedbackLost ? "feedback_lost" : "ok");
      m_sweep = SweepState_t{.step = m_sweep.step + 1, .stepStartUs = nowUs};
    }
    return static_cast<uint32_t>(pulse);
  }

  /// Queue one CSV row.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] snap the axis's snapshot.
  /// @param[in] shaped the shaper's output.
  /// @param[in] pulseUs the pulse width sent, in µs; none while stopped.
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
    m_printer.post("%llu,%u,%u,%.4f,%.2f,%d,%u,%s,%s,%.2f,%d\n",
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

  bench::CsvPrinter m_printer{CSV_HEADER}; ///< Output.

  SweepState_t m_sweep;                ///< Sweep progress; control task only.
  std::optional<TrackStart_t> m_track; ///< Track start, once set; control task only.
  uint64_t m_commandUs{};              ///< When the current command began; control task only.
  bool m_settledReported{};            ///< "settled" printed for this command; control task only.
};

} // namespace

/// ESP-IDF application entry point.
extern "C" void app_main()
{
  static Bench app{bench::startServoDrivers().az};
  app.start();
  std::printf("Servo bench ready: control GPIO %d, feedback GPIO %d. Type 'help'.\n",
              bench::AZ_CONTROL_GPIO, bench::AZ_FEEDBACK_GPIO);
}
