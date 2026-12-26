/// @file
/// telescope-sim entry point and composition root: the firmware core on simulated hardware.

#include "core/axis_id.hpp"
#include "core/config/config.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/gps/gps.hpp"
#include "core/link_state.hpp"
#include "core/log/event_logger.hpp"
#include "core/log/log_forwarder.hpp"
#include "core/log/log_line.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/telemetry/telemetry.hpp"
#include "runtime/camera_runner.hpp"
#include "runtime/ota_service.hpp"
#include "sim/clock.hpp"
#include "sim/file_firmware_target.hpp"
#include "sim/file_settings_store.hpp"
#include "sim/gps_stream.hpp"
#include "sim/hardware.hpp"
#include "sim/imu.hpp"
#include "sim/key_value_file.hpp"
#include "sim/log_ring.hpp"
#include "sim/mount.hpp"
#include "sim/reboot_args.hpp"
#include "sim/runtime.hpp"
#include "sim/scenario.hpp"
#include "sim/scenario_runner.hpp"
#include "sim/sim_camera.hpp"
#include "sim/truth_publisher.hpp"

#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <expected>
#include <iterator>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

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
    .logForwarder = {.minLevel = starfinder_LogLevel_LOG_LEVEL_INFO, .linesPerStep = 16},
};

/// UDP port on 127.0.0.1 that gets the truth channel when `--truth-port` is not given. Not 8002:
/// that is the log port, and both go to the same machine here.
constexpr uint16_t DEFAULT_TRUTH_PORT{8003};

/// Command-line options.
struct Options_t
{
  std::string settingsPath{DEFAULT_SETTINGS}; ///< The settings file.
  sim::RuntimePorts_t ports;                  ///< Where to listen and send.
  uint16_t truthPort{DEFAULT_TRUTH_PORT};     ///< UDP port of the truth channel; 0 disables it.
  std::optional<std::string> scenarioPath;    ///< The scenario file, or none for the defaults.
  std::optional<std::string> otaDir; ///< The firmware slot's directory, or none for the default.
};

/// Print the usage line.
void usage()
{
  (void)std::fputs("usage: telescope-sim [--settings FILE] [--scenario FILE] [--port TCP_PORT] "
                   "[--telemetry-port UDP_PORT] [--log-port UDP_PORT] [--truth-port UDP_PORT] "
                   "[--ota-dir DIR] [--ota-port TCP_PORT] [--capture-port TCP_PORT] "
                   "[--live-view-port UDP_PORT]\n",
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
    if (name == "--scenario")
    {
      options.scenarioPath = value;
      continue;
    }
    if (name == "--ota-dir")
    {
      options.otaDir = value;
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
    else if (name == "--log-port")
    {
      options.ports.log = *port;
    }
    else if (name == "--truth-port")
    {
      options.truthPort = *port;
    }
    else if (name == "--ota-port")
    {
      options.ports.ota = *port;
    }
    else if (name == "--capture-port")
    {
      options.ports.capture = *port;
    }
    else if (name == "--live-view-port")
    {
      options.ports.liveView = *port;
    }
    else
    {
      usage();
      return std::nullopt;
    }
  }
  return options;
}

/// @param[in] path the scenario file, or none.
/// @return the default scenario with the file applied, or none (after printing why) if the file
///         cannot be read or is not understood.
std::optional<sim::Scenario_t> loadScenario(const std::optional<std::string>& path)
{
  if (!path)
  {
    return sim::defaultScenario();
  }
  const auto scenario{sim::readKeyValueFile(*path).and_then(
      [](const std::vector<sim::KeyValue_t>& entries)
      { return sim::applyKeyValues(sim::defaultScenario(), entries); })};
  if (!scenario)
  {
    if (scenario.error().line == 0)
    {
      (void)std::fprintf(stderr, "scenario: %s\n", scenario.error().what.c_str());
    }
    else
    {
      (void)std::fprintf(stderr, "scenario: line %zu: %s\n", scenario.error().line,
                         scenario.error().what.c_str());
    }
    return std::nullopt;
  }
  return *scenario;
}

/// Name of a mode, for logging.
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
  return "unknown";
}

/// The simulator's per-tick hooks: mode changes are logged, and every tick goes to the event
/// detector. The OTA session is ticked by `sim::Runtime`, so no OTA failure is reported here.
class SimHooks final : public sim::ControlHooks
{
public:
  /// @param[in] events the detector that records events from each tick's snapshot.
  explicit SimHooks(core::TickEventDetector& events) : m_events{events} {}

  core::TickInputs_t inputs(uint64_t /*nowUs*/, core::LinkState link) override
  {
    return {.link = link, .otaFailed = false};
  }

  void ticked(const core::ControlSnapshot_t& snapshot,
              std::span<const core::IntentResult_t> /*results*/) override
  {
    m_events.observe(snapshot);
    if (snapshot.supervisor.mode != m_lastMode)
    {
      m_lastMode = snapshot.supervisor.mode;
      (void)std::printf("mode %s\n", modeName(m_lastMode));
      (void)std::fflush(stdout);
    }
  }

private:
  core::TickEventDetector& m_events;       ///< Records events; control thread only.
  core::Mode m_lastMode{core::Mode::HOLD}; ///< Last mode logged; control thread only.
};

/// Restart the simulator as a reboot does: execute this program again with its own arguments,
/// the command, OTA and capture ports pinned to the ones bound, so clients reconnect to the same
/// place.
/// Every socket is close-on-exec; standard input and output stay open and are inherited.
///
/// @param[in] argv the program's arguments, the program name first.
/// @param[in] commandPort the bound command port.
/// @param[in] otaPort the bound OTA port.
/// @param[in] capturePort the bound capture port.
/// @return only if `execv` fails: 1, after printing why.
int reboot(std::span<char* const> argv, uint16_t commandPort, uint16_t otaPort,
           uint16_t capturePort)
{
  std::vector<std::string> args{sim::rebootArgs(argv, commandPort, otaPort, capturePort)};
  std::vector<char*> pointers;
  pointers.reserve(args.size() + 1);
  // cppcheck-suppress constParameterReference ; false positive: `data` must give a mutable pointer.
  const auto characters = [](std::string& arg)
  {
    return arg.data();
  };
  std::ranges::transform(args, std::back_inserter(pointers), characters);
  pointers.push_back(nullptr);
  execv("/proc/self/exe", pointers.data());
  (void)std::fprintf(stderr, "cannot reboot: %s\n", std::strerror(errno));
  return 1;
}

} // namespace

/// Build the telescope on simulated hardware and run it until SIGINT or SIGTERM; restart it on
/// SIGUSR1, which the runtime raises when a firmware update asks for a reboot.
///
/// @param[in] argc the number of arguments.
/// @param[in] argv the arguments; the first is the program's name.
int main(int argc, char** argv)
{
  const std::optional<Options_t> options{
      parseOptions(std::span{argv, static_cast<std::size_t>(argc)}.subspan(1))};
  if (!options)
  {
    return 2;
  }
  const std::optional<sim::Scenario_t> scenario{loadScenario(options->scenarioPath)};
  if (!scenario)
  {
    return 2;
  }

  // Block the stop and reboot signals before any thread starts, so every thread inherits the
  // mask and only `sigwait` below receives them.
  sigset_t stopSignals{};
  sigemptyset(&stopSignals);
  sigaddset(&stopSignals, SIGINT);
  sigaddset(&stopSignals, SIGTERM);
  sigaddset(&stopSignals, SIGUSR1);
  pthread_sigmask(SIG_BLOCK, &stopSignals, nullptr);

  (void)std::printf("telescope-sim %s\n", VERSION);
  if (options->scenarioPath)
  {
    (void)std::printf("scenario: %s\n", options->scenarioPath->c_str());
  }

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

  sim::FileFirmwareTarget firmware{options->otaDir.value_or(options->settingsPath + ".ota"),
                                   sim::SIM_SLOT_SIZE_BYTES};
  runtime::OtaService ota{firmware};

  sim::Mount mount{scenario->mount};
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
  sim::SimImu imu{mount, clock, scenario->imu};
  sim::SimGpsStream gpsStream{clock, scenario->gps};

  core::Gps gps{config.current().gps, gpsStream};
  core::ControlLoop loop{config.current().control,
                         {.az = {.capture = azCapture, .pwm = azPwm},
                          .el = {.capture = elCapture, .pwm = elPwm},
                          .focus = {.capture = focusCapture, .pwm = focusPwm},
                          .elLow = elLow,
                          .elHigh = elHigh,
                          .focusLow = focusLow,
                          .focusHigh = focusHigh,
                          .imu = imu,
                          .ota = &ota}};
  sim::LogRing logRing;
  core::TickEventDetector tickEvents;
  core::NetworkEventDetector networkEvents;
  core::LogForwarder forwarder{logRing, core::toCoreLevel(config.current().logForwarder.minLevel),
                               config.current().logForwarder.linesPerStep};
  networkEvents.bootConfig(clock.nowUs(), config.snapshot());
  SimHooks hooks{tickEvents};
  core::Telemetry telemetry{VERSION, config.current().network.telemetryRateHz};
  sim::SimCamera camera;
  runtime::CameraRunner cameraRunner{camera};
  core::CommandDispatcher dispatcher{VERSION, telemetry, config, &cameraRunner};
  sim::Runtime runtime{
      clock,
      loop,
      hooks,
      dispatcher,
      telemetry,
      config,
      gps,
      ota,
      {.forwarder = forwarder, .tickEvents = tickEvents, .networkEvents = networkEvents},
      cameraRunner,
      options->ports};

  if (const std::expected<void, int> started{runtime.start()}; !started)
  {
    (void)std::fprintf(stderr, "cannot start: %s\n", std::strerror(started.error()));
    return 1;
  }
  (void)std::printf("listening on port %u\n", static_cast<unsigned>(runtime.commandPort()));
  (void)std::printf("ota on port %u\n", static_cast<unsigned>(runtime.otaPort()));
  (void)std::printf("capture on port %u\n", static_cast<unsigned>(runtime.capturePort()));

  std::optional<sim::TruthPublisher> truth;
  if (options->truthPort != 0)
  {
    truth.emplace(clock, mount, scenario->imu, gpsStream, options->truthPort);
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

  // Scenario events and fault commands on standard input, from here on. Run in the background
  // of a shell, reading the terminal would stop the simulator (SIGTTIN); ignored, the read
  // fails instead and the runner stops reading.
  (void)std::signal(SIGTTIN, SIG_IGN);
  sim::ScenarioRunner scenarioRunner{clock,        mount,  gpsStream, scenario->events,
                                     STDIN_FILENO, stdout, stderr,    &logRing};
  scenarioRunner.start();

  int signal{};
  sigwait(&stopSignals, &signal);
  if (signal != SIGUSR1)
  {
    (void)std::printf("stopping (%s)\n", signal == SIGINT ? "SIGINT" : "SIGTERM");
  }
  scenarioRunner.stop();
  if (truth)
  {
    truth->stop();
  }
  runtime.stop();
  if (signal == SIGUSR1)
  {
    (void)std::printf("rebooting\n");
    (void)std::fflush(stdout);
    return reboot(std::span{argv, static_cast<std::size_t>(argc)}, runtime.commandPort(),
                  runtime.otaPort(), runtime.capturePort());
  }
  return 0;
}
