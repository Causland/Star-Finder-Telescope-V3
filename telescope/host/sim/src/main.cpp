/// @file
/// telescope-sim entry point and composition root: the firmware core on simulated hardware.

#include "core/axis_id.hpp"
#include "core/config/config.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/gps/gps.hpp"
#include "core/link_state.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/telemetry/telemetry.hpp"
#include "sim/clock.hpp"
#include "sim/file_settings_store.hpp"
#include "sim/gps_stream.hpp"
#include "sim/hardware.hpp"
#include "sim/imu.hpp"
#include "sim/mount.hpp"
#include "sim/runtime.hpp"
#include "sim/truth_publisher.hpp"

#include <charconv>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <expected>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace
{

/// Version reported in `Hello` and telemetry.
constexpr const char* VERSION{"sim"};

/// Settings file used when `--settings` is not given.
constexpr const char* DEFAULT_SETTINGS{"telescope-sim-settings.bin"};

// Firmware defaults, as in main/main.cpp: the servo bench calibration on every axis (gear
// ratio 1). The simulated servos below match them.

/// Every axis: the bench servo.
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

/// Control loop defaults.
constexpr core::ControlLoopConfig_t CONTROL_CONFIG{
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

/// Every tunable's default.
constexpr core::Config_t DEFAULTS{
    .control = CONTROL_CONFIG,
    .network = {.telemetryRateHz = 10.0F, .linkSilenceTimeoutUs = 3'000'000},
    .gps = {.staleTimeoutUs = 5'000'000},
};

/// The simulated mount: servos as the bench servo (`sim::ServoParams_t`'s defaults match
/// `AXIS_CONFIG`), gear ratio 1 as the config says, and the mechanical ends.
///
/// Elevation starts at 45°, clear of the IMU horizon limit (10°). Its low switch, at 3°, is
/// the mechanical backstop below that limit, with the hard stop at 0° (the tube level); the
/// high switch is at the zenith, 90°, with the stop 3° past it. 3° covers the coast after the
/// firmware stops at a switch: at the 30 °/s elevation cap, under 2° with a 10 ms tick and the
/// servo's 40 ms lag. Focus has 400° of travel, starts in the middle, and has a switch 10°
/// inside each stop. Azimuth turns without limit.
sim::MountParams_t mountParams()
{
  sim::MountParams_t params{};
  sim::AxisParams_t& el{params.axes.at(core::EL)};
  el.startDeg = 45.0;
  el.low = {.stopDeg = 0.0, .switchDeg = 3.0};
  el.high = {.stopDeg = 93.0, .switchDeg = 90.0};
  sim::AxisParams_t& focus{params.axes.at(core::FOCUS)};
  focus.low = {.stopDeg = -200.0, .switchDeg = -190.0};
  focus.high = {.stopDeg = 200.0, .switchDeg = 190.0};
  return params;
}

/// The simulated IMU: a level base whose azimuth zero points 20° east of true north, the
/// Earth's field of a mid-latitude site, a small hard-iron offset (the servo magnets), and
/// small noise.
sim::ImuParams_t imuParams()
{
  return {.baseHeadingDeg = 20.0,
          .basePitchDeg = 0.0,
          .baseRollDeg = 0.0,
          .field = {.totalUT = 52.0, .inclinationDeg = 66.0, .declinationDeg = 6.0},
          .accelBiasG = {},
          .accelNoiseG = 0.002,
          .magBiasUT = {.x = 2.0, .y = -1.5, .z = 1.0},
          .magNoiseUT = 0.3,
          .samplePeriodUs = 20'000,
          .seed = 1};
}

/// The simulated GPS receiver: a generic mid-latitude site, first fix 5 s after startup.
sim::GpsParams_t gpsParams()
{
  return {.latDeg = 40.0,
          .lonDeg = -100.0,
          .altM = 800.0,
          .timeToFixUs = 5'000'000,
          .neverFix = false,
          .baud = 9600,
          .rxBufferBytes = 1024};
}

/// UDP port on 127.0.0.1 that gets the truth channel when `--truth-port` is not given.
constexpr uint16_t DEFAULT_TRUTH_PORT{8002};

/// Command-line options.
struct Options_t
{
  std::string settingsPath{DEFAULT_SETTINGS}; ///< The settings file.
  sim::RuntimePorts_t ports;                  ///< Where to listen and send.
  uint16_t truthPort{DEFAULT_TRUTH_PORT};     ///< UDP port of the truth channel; 0 disables it.
};

/// Print the usage line.
void usage()
{
  (void)std::fputs("usage: telescope-sim [--settings FILE] [--port TCP_PORT] "
                   "[--telemetry-port UDP_PORT] [--truth-port UDP_PORT]\n",
                   stderr);
}

/// @param[in] text a port number.
/// @return the port, or none unless the whole text is a number from 0 to 65535.
std::optional<uint16_t> parsePort(std::string_view text)
{
  uint16_t port{};
  const char* last{std::to_address(text.end())};
  const auto [end, error]{std::from_chars(std::to_address(text.begin()), last, port)};
  if (error != std::errc{} || end != last)
  {
    return std::nullopt;
  }
  return port;
}

/// @param[in] args the arguments after the program name.
/// @return the options, or none (after printing why) if they are not understood.
std::optional<Options_t> parseOptions(std::span<char*> args)
{
  Options_t options;
  for (std::size_t i{}; i < args.size(); ++i)
  {
    const std::string_view name{args.subspan(i).front()};
    if (i + 1 >= args.size())
    {
      usage();
      return std::nullopt;
    }
    ++i;
    const std::string_view value{args.subspan(i).front()};
    if (name == "--settings")
    {
      options.settingsPath = value;
      continue;
    }
    const std::optional<uint16_t> port{parsePort(value)};
    if (!port)
    {
      (void)std::fprintf(stderr, "%.*s: not a port: %.*s\n", static_cast<int>(name.size()),
                         name.data(), static_cast<int>(value.size()), value.data());
      return std::nullopt;
    }
    if (name == "--port")
    {
      options.ports.command = *port;
    }
    else if (name == "--telemetry-port")
    {
      options.ports.telemetry = *port;
    }
    else if (name == "--truth-port")
    {
      options.truthPort = *port;
    }
    else
    {
      usage();
      return std::nullopt;
    }
  }
  return options;
}

/// Name of a mode, for logging.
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
  return "unknown";
}

/// The simulator's per-tick hooks: no OTA, and mode changes are logged.
class SimHooks final : public sim::ControlHooks
{
public:
  core::TickInputs_t inputs(uint64_t /*nowUs*/, core::LinkState link) override
  {
    return {.link = link, .otaFailed = false};
  }

  void ticked(const core::ControlSnapshot_t& snapshot,
              std::span<const core::IntentResult_t> /*results*/) override
  {
    if (snapshot.supervisor.mode != m_lastMode)
    {
      m_lastMode = snapshot.supervisor.mode;
      (void)std::printf("mode %s\n", modeName(m_lastMode));
      (void)std::fflush(stdout);
    }
  }

private:
  core::Mode m_lastMode{core::Mode::HOLD}; ///< Last mode logged; control thread only.
};

} // namespace

/// Build the telescope on simulated hardware and run it until SIGINT or SIGTERM.
int main(int argc, char** argv)
{
  const std::optional<Options_t> options{
      parseOptions(std::span{argv, static_cast<std::size_t>(argc)}.subspan(1))};
  if (!options)
  {
    return 2;
  }

  // Block the stop signals before any thread starts, so every thread inherits the mask and
  // only `sigwait` below receives them.
  sigset_t stopSignals{};
  sigemptyset(&stopSignals);
  sigaddset(&stopSignals, SIGINT);
  sigaddset(&stopSignals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stopSignals, nullptr);

  (void)std::printf("telescope-sim %s\n", VERSION);

  const sim::Clock clock;
  sim::FileSettingsStore settings{options->settingsPath};
  core::ConfigStore config{DEFAULTS, settings};
  if (const auto& field{config.invalidField()})
  {
    (void)std::printf("config: %s (%s), booting on defaults\n",
                      core::sourceName(config.snapshot().source), field->data());
  }
  else
  {
    (void)std::printf("config: %s\n", core::sourceName(config.snapshot().source));
  }

  sim::Mount mount{mountParams()};
  sim::SimPwmOutput azPwm{mount, clock, core::AxisId::AZ};
  sim::SimPwmOutput elPwm{mount, clock, core::AxisId::EL};
  sim::SimPwmOutput focusPwm{mount, clock, core::AxisId::FOCUS};
  sim::SimPulseCapture azCapture{mount, clock, core::AxisId::AZ};
  sim::SimPulseCapture elCapture{mount, clock, core::AxisId::EL};
  sim::SimPulseCapture focusCapture{mount, clock, core::AxisId::FOCUS};
  sim::SimLimitSwitch elLow{mount, clock, core::AxisId::EL, sim::LimitEnd::LOW};
  sim::SimLimitSwitch elHigh{mount, clock, core::AxisId::EL, sim::LimitEnd::HIGH};
  sim::SimLimitSwitch focusLow{mount, clock, core::AxisId::FOCUS, sim::LimitEnd::LOW};
  sim::SimLimitSwitch focusHigh{mount, clock, core::AxisId::FOCUS, sim::LimitEnd::HIGH};
  sim::SimImu imu{mount, clock, imuParams()};
  sim::SimGpsStream gpsStream{clock, gpsParams()};

  core::Gps gps{config.current().gps, gpsStream};
  core::ControlLoop loop{config.current().control,
                         {.az = {.capture = azCapture, .pwm = azPwm},
                          .el = {.capture = elCapture, .pwm = elPwm},
                          .focus = {.capture = focusCapture, .pwm = focusPwm},
                          .elLow = elLow,
                          .elHigh = elHigh,
                          .focusLow = focusLow,
                          .focusHigh = focusHigh,
                          .imu = imu}};
  SimHooks hooks;
  core::Telemetry telemetry{VERSION, config.current().network.telemetryRateHz};
  core::CommandDispatcher dispatcher{VERSION, telemetry, config};
  sim::Runtime runtime{clock, loop, hooks, dispatcher, telemetry, config, gps, options->ports};

  if (const std::expected<void, int> started{runtime.start()}; !started)
  {
    (void)std::fprintf(stderr, "cannot start: %s\n", std::strerror(started.error()));
    return 1;
  }
  (void)std::printf("listening on port %u\n", static_cast<unsigned>(runtime.commandPort()));

  std::optional<sim::TruthPublisher> truth;
  if (options->truthPort != 0)
  {
    truth.emplace(clock, mount, options->truthPort);
    if (const std::expected<void, int> started{truth->start()}; !started)
    {
      (void)std::fprintf(stderr, "cannot start the truth channel: %s\n",
                         std::strerror(started.error()));
      runtime.stop();
      return 1;
    }
    (void)std::printf("truth to port %u\n", static_cast<unsigned>(options->truthPort));
  }
  (void)std::fflush(stdout);

  int signal{};
  sigwait(&stopSignals, &signal);
  (void)std::printf("stopping (%s)\n", signal == SIGINT ? "SIGINT" : "SIGTERM");
  if (truth)
  {
    truth->stop();
  }
  runtime.stop();
  return 0;
}
