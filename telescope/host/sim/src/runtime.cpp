/// @file
/// The simulator's execution model: the network loop, the control loop, the OTA channel and the
/// camera on four threads.

#include "sim/runtime.hpp"

#include <unistd.h>

#include <chrono>
#include <csignal>

namespace sim
{

namespace
{

/// Control loop period: 100 Hz, as on the ESP32.
constexpr std::chrono::microseconds CONTROL_PERIOD{10'000};

/// Longest the OTA thread blocks on its sockets in one pass, in ms: also bounds how long `stop`
/// takes.
constexpr int OTA_WAIT_MS{10};

} // namespace

Runtime::Runtime(const Clock& clock, const runtime::TaskParts_t& parts,
                 const runtime::RuntimePorts_t& ports)
    : m_clock{clock}, m_loops{parts, *this, ports}
{
}

Runtime::~Runtime()
{
  stop();
}

std::expected<void, runtime::OpenError_t> Runtime::start()
{
  if (const std::expected<void, runtime::OpenError_t> opened{m_loops.open()}; !opened)
  {
    return opened;
  }
  m_networkThread = std::thread{[this]
                                {
                                  while (!m_stopping.load())
                                  {
                                    m_loops.networkPass();
                                  }
                                }};
  m_controlThread = std::thread{[this] { runControl(); }};
  m_otaThread = std::thread{[this] { runOta(); }};
  m_cameraThread = std::thread{[this]
                               {
                                 while (!m_stopping.load())
                                 {
                                   const std::chrono::milliseconds pause{m_loops.cameraPass()};
                                   std::this_thread::sleep_for(pause);
                                 }
                               }};
  return {};
}

void Runtime::stop()
{
  m_stopping.store(true);
  for (std::thread* thread : {&m_networkThread, &m_controlThread, &m_otaThread, &m_cameraThread})
  {
    if (thread->joinable())
    {
      thread->join();
    }
  }
}

/// @details Ticks on a fixed schedule, as `xTaskDelayUntil` does: a tick that starts after the
/// next one was due counts as an overrun, and the schedule moves on from now rather than
/// running the missed ticks back to back.
void Runtime::runControl()
{
  std::chrono::steady_clock::time_point wake{std::chrono::steady_clock::now()};
  while (!m_stopping.load())
  {
    wake += CONTROL_PERIOD;
    const std::chrono::steady_clock::time_point now{std::chrono::steady_clock::now()};
    const bool overran{now >= wake};
    if (overran)
    {
      wake = now;
    }
    else
    {
      std::this_thread::sleep_until(wake);
    }
    m_loops.controlPass(overran);
  }
}

/// @details The reboot is raised once; the thread then returns and the signal's waiter stops the
/// runtime.
void Runtime::runOta()
{
  while (!m_stopping.load())
  {
    if (m_loops.otaPass(OTA_WAIT_MS))
    {
      std::this_thread::sleep_for(std::chrono::milliseconds{runtime::REBOOT_DELAY_MS});
      if (!m_stopping.load())
      {
        (void)kill(getpid(), SIGUSR1);
      }
      return;
    }
  }
}

uint64_t Runtime::nowUs() const
{
  return m_clock.nowUs();
}

uint32_t Runtime::freeHeapBytes() const
{
  return 0; // the host has no fixed heap to measure
}

bool Runtime::putIntent(const core::Intent_t& intent)
{
  return m_intents.tryPush(intent);
}

std::optional<core::Intent_t> Runtime::takeIntent()
{
  return m_intents.tryPop();
}

void Runtime::putResult(const core::IntentResult_t& result)
{
  (void)m_results.tryPush(result);
}

std::optional<core::IntentResult_t> Runtime::waitResult(uint32_t timeoutMs)
{
  return m_results.popFor(std::chrono::milliseconds{timeoutMs});
}

void Runtime::publishSnapshot(const core::ControlSnapshot_t& snapshot)
{
  const std::scoped_lock lock{m_snapshotLock};
  m_published = snapshot;
}

void Runtime::copySnapshot(std::optional<core::ControlSnapshot_t>& snapshot)
{
  const std::scoped_lock lock{m_snapshotLock};
  snapshot = m_published;
}

} // namespace sim
