/// @file
/// The simulator's execution model: the network loop and the control loop on two threads.

#include "sim/runtime.hpp"

#include <array>
#include <chrono>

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

} // namespace

Runtime::Runtime(const Clock& clock, core::ControlLoop& loop, ControlHooks& hooks,
                 core::CommandDispatcher& dispatcher, core::Telemetry& telemetry,
                 core::ConfigStore& config, core::Gps& gps, RuntimePorts_t ports)
    : m_clock{clock}, m_loop{loop}, m_hooks{hooks}, m_dispatcher{dispatcher}, m_gps{gps},
      m_ports{ports},
      m_network{m_server, dispatcher, config.current().network.linkSilenceTimeoutUs},
      m_publisher{m_server, telemetry, m_sender, config, ports.telemetry}, m_runner{loop}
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
  if (const std::expected<void, int> opened{m_sender.open()}; !opened)
  {
    return opened;
  }
  m_networkThread = std::thread{[this] { runNetwork(); }};
  m_controlThread = std::thread{[this] { runControl(); }};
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
}

uint16_t Runtime::commandPort() const
{
  return m_server.port();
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
    m_gps.step(now);
    publishTelemetry(now);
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
  m_publisher.publish(m_telemetrySnapshot, m_network.snapshot(), m_gps.fix(), FREE_HEAP_BYTES);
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
    const core::TickInputs_t inputs{m_hooks.inputs(nowUs, m_link.load())};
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
    m_hooks.ticked(m_loop.snapshot(), results);
  }
}

} // namespace sim
