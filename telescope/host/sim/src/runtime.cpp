/// @file
/// The simulator's execution model: the network loop, the control loop, the OTA channel and the
/// camera on four threads.

#include "sim/runtime.hpp"

#include "core/log/log_line.hpp"

#include <unistd.h>

#include <array>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <span>

namespace sim
{

namespace
{

/// Control loop period: 100 Hz, as on the ESP32.
constexpr std::chrono::microseconds CONTROL_PERIOD{10'000};

/// Longest the network thread blocks in one pass, in ms, as on the ESP32.
constexpr int NETWORK_WAIT_MS{10};

/// Free heap reported in telemetry: the host has no fixed heap to measure, so 0.
constexpr uint32_t FREE_HEAP_BYTES{0};

/// Event records drained from a detector at a time.
constexpr std::size_t EVENT_BATCH{8};

/// Longest the OTA thread blocks on its sockets in one pass, in ms.
constexpr int OTA_WAIT_MS{10};

/// How long the OTA thread waits after the session asks for a reboot before raising it, so the
/// telemetry and replies already due go out first.
constexpr std::chrono::milliseconds REBOOT_DELAY{200};

/// How long the camera thread sleeps between steps while the camera is idle.
constexpr std::chrono::milliseconds CAMERA_IDLE_PERIOD{10};

/// How long the camera thread sleeps between steps while live view or a photo runs: short, so a
/// frame's chunks go out well within the live-view period, but never a spin.
constexpr std::chrono::milliseconds CAMERA_ACTIVE_PERIOD{2};

} // namespace

Runtime::Runtime(const Clock& clock, core::ControlLoop& loop, ControlHooks& hooks,
                 core::CommandDispatcher& dispatcher, core::Telemetry& telemetry,
                 core::ConfigStore& config, core::Gps& gps, runtime::OtaService& ota,
                 LogWiring_t logs, runtime::CameraRunner& camera, RuntimePorts_t ports)
    : m_clock{clock}, m_loop{loop}, m_hooks{hooks}, m_dispatcher{dispatcher}, m_gps{gps},
      m_ota{ota}, m_logs{logs}, m_ports{ports},
      m_network{m_server, dispatcher, config.current().network.linkSilenceTimeoutUs},
      m_publisher{m_server, telemetry, m_sender, config, ports.telemetry},
      m_logPublisher{m_server, m_sender, ports.log}, m_runner{loop}, m_otaServer{ota},
      m_camera{camera}, m_captureServer{m_liveViewSender, ports.liveView}
{
}

Runtime::~Runtime()
{
  stop();
}

std::expected<void, int> Runtime::start()
{
  if (const std::expected<void, int> listening{m_server.listen(m_ports.command)}; !listening)
  {
    return listening;
  }
  if (const std::expected<void, int> listening{m_otaServer.listen(m_ports.ota)}; !listening)
  {
    return listening;
  }
  if (const std::expected<void, int> listening{m_captureServer.listen(m_ports.capture)}; !listening)
  {
    return listening;
  }
  if (const std::expected<void, int> opened{m_sender.open()}; !opened)
  {
    return opened;
  }
  if (const std::expected<void, int> opened{m_liveViewSender.open()}; !opened)
  {
    return opened;
  }
  m_dispatcher.setOtaPort(m_otaServer.port());
  m_camera.setCapturePort(m_captureServer.port());
  m_networkThread = std::thread{[this] { runNetwork(); }};
  m_controlThread = std::thread{[this] { runControl(); }};
  m_otaThread = std::thread{[this] { runOta(); }};
  m_cameraThread = std::thread{[this] { runCamera(); }};
  return {};
}

void Runtime::stop()
{
  m_stopping.store(true);
  if (m_networkThread.joinable())
  {
    m_networkThread.join();
  }
  if (m_controlThread.joinable())
  {
    m_controlThread.join();
  }
  if (m_otaThread.joinable())
  {
    m_otaThread.join();
  }
  if (m_cameraThread.joinable())
  {
    m_cameraThread.join();
  }
}

uint16_t Runtime::commandPort() const
{
  return m_server.port();
}

uint16_t Runtime::otaPort() const
{
  return m_otaServer.port();
}

uint16_t Runtime::capturePort() const
{
  return m_captureServer.port();
}

/// @details The same pass as `esp32::Runtime::runNetwork`: while a request is in flight or a
/// response is still going out, wait on the results queue; otherwise wait on the socket. Either
/// wait ends within `NETWORK_WAIT_MS`.
void Runtime::runNetwork()
{
  std::array<core::IntentResult_t, RESULT_QUEUE_DEPTH> results{};
  while (!m_stopping.load())
  {
    std::size_t count{};
    if (m_dispatcher.inFlight() || m_server.sending())
    {
      if (const std::optional<core::IntentResult_t> result{
              m_results.popFor(std::chrono::milliseconds{NETWORK_WAIT_MS})})
      {
        results.at(count) = *result;
        ++count;
      }
    }
    else
    {
      m_server.wait(NETWORK_WAIT_MS);
    }
    while (count < results.size())
    {
      const std::optional<core::IntentResult_t> result{m_results.tryPop()};
      if (!result)
      {
        break;
      }
      results.at(count) = *result;
      ++count;
    }

    const uint64_t now{m_clock.nowUs()};
    if (const std::optional<core::Intent_t> intent{
            m_network.step(now, std::span{results}.first(count))})
    {
      if (!m_intents.tryPush(*intent))
      {
        m_network.busy(now);
      }
    }
    m_link.store(m_network.snapshot().state);
    // The command server is the network thread's alone, so its client's address is read here
    // and handed over for the camera thread's live view.
    m_captureServer.setLiveViewAddress(m_server.clientAddress());
    m_gps.step(now);
    publishTelemetry(now);
    forwardLogs(now);
  }
}

void Runtime::publishTelemetry(uint64_t nowUs)
{
  if (!m_publisher.due(nowUs))
  {
    return;
  }
  {
    const std::scoped_lock lock{m_snapshotLock};
    m_telemetrySnapshot = m_published;
  }
  m_publisher.publish(m_telemetrySnapshot, {.link = m_network.snapshot(),
                                            .gps = m_gps.fix(),
                                            .freeHeapBytes = FREE_HEAP_BYTES,
                                            .logLinesDropped = m_logs.forwarder.dropped(),
                                            .ota = m_ota.snapshot(),
                                            .camera = m_camera.snapshot()});
}

/// @details Event lines are formatted here, on the network thread, from the compact records the
/// detectors hold; the control tick only records them. Tick events go first, then network ones;
/// the two rings are not merged by time.
void Runtime::forwardLogs(uint64_t nowUs)
{
  if (m_ports.log == 0)
  {
    return; // log output turned off
  }
  const core::LinkState link{m_network.snapshot().state};
  m_logs.networkEvents.observe(nowUs, link, m_gps.fix());
  std::array<core::EventRecord_t, EVENT_BATCH> batch{};
  for (const bool tick : {true, false})
  {
    for (;;)
    {
      const std::size_t count{tick ? m_logs.tickEvents.drain(batch)
                                   : m_logs.networkEvents.drain(batch)};
      for (const core::EventRecord_t& record : std::span{batch}.first(count))
      {
        m_logs.forwarder.push(core::formatEvent(record));
      }
      if (count < batch.size())
      {
        break;
      }
    }
  }
  m_logs.forwarder.observeEventDrops(link,
                                     m_logs.tickEvents.dropped() + m_logs.networkEvents.dropped());
  m_logs.forwarder.step(link, m_logPublisher);
}

/// @details Ticks on a fixed schedule, as `vTaskDelayUntil` does: a tick that starts after the
/// next one was due counts as an overrun, and the schedule moves on from now rather than
/// running the missed ticks back to back.
void Runtime::runControl()
{
  std::chrono::steady_clock::time_point wake{std::chrono::steady_clock::now()};
  while (!m_stopping.load())
  {
    wake += CONTROL_PERIOD;
    const std::chrono::steady_clock::time_point now{std::chrono::steady_clock::now()};
    if (now >= wake)
    {
      m_loop.noteOverrun();
      wake = now;
    }
    else
    {
      std::this_thread::sleep_until(wake);
    }

    const uint64_t nowUs{m_clock.nowUs()};
    core::TickInputs_t inputs{m_hooks.inputs(nowUs, m_link.load())};
    // Never waits behind a flash write: the service only tries its lock here.
    inputs.updateActive = m_ota.tick(nowUs, inputs.link);
    const std::span<const core::IntentResult_t> results{
        m_runner.tick(nowUs, inputs, [this] { return m_intents.tryPop(); })};
    for (const core::IntentResult_t& result : results)
    {
      if (runtime::isNetworkTag(result.tag))
      {
        // Cannot fill: one network request is in flight at a time.
        (void)m_results.tryPush(result);
      }
    }
    {
      const std::scoped_lock lock{m_snapshotLock};
      m_published = m_loop.snapshot();
    }
    m_updating.store(m_loop.snapshot().supervisor.mode == core::Mode::UPDATING);
    m_hooks.ticked(m_loop.snapshot(), results);
  }
}

/// @details The OTA counterpart of `runNetwork`: one socket pass, then the reboot check. Both
/// may wait behind a flash write, which is why they run here and nowhere else. The reboot is
/// raised once; the thread then returns and the signal's waiter stops the runtime.
void Runtime::runOta()
{
  while (!m_stopping.load())
  {
    m_otaServer.poll(m_clock.nowUs(), OTA_WAIT_MS);
    if (m_ota.rebootRequested())
    {
      std::this_thread::sleep_for(REBOOT_DELAY);
      if (!m_stopping.load())
      {
        (void)kill(getpid(), SIGUSR1);
      }
      return;
    }
  }
}

/// @details One bounded step per pass, with the Updating flag of the last tick. The thread sleeps
/// between steps, briefly while the camera has work and longer while it is idle, so it never
/// spins; a step never waits on a socket.
void Runtime::runCamera()
{
  while (!m_stopping.load())
  {
    m_camera.step(m_clock.nowUs(), m_updating.load(), m_captureServer);
    const bool idle{m_camera.snapshot().state == core::CameraState::IDLE};
    std::this_thread::sleep_for(idle ? CAMERA_IDLE_PERIOD : CAMERA_ACTIVE_PERIOD);
  }
}

} // namespace sim
