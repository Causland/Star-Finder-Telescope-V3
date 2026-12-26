/// @file
/// The simulator's execution model: the network loop, the control loop, the OTA channel and the
/// camera on four threads.

#pragma once

#include "core/control/control_loop.hpp"
#include "runtime/task_loops.hpp"
#include "sim/bounded_queue.hpp"
#include "sim/clock.hpp"

#include <atomic>
#include <cstdint>
#include <expected>
#include <mutex>
#include <optional>
#include <thread>

namespace sim
{

/// Runs `runtime::TaskLoops` on one thread per task: the host counterpart of `esp32::Runtime`.
///
/// The control thread ticks at 100 Hz; the others run their passes back to back. Intents and
/// results cross in bounded queues and each tick's snapshot under a mutex. When an update asks
/// for a reboot, the OTA thread waits (`runtime::REBOOT_DELAY_MS`) and raises `SIGUSR1` in the
/// process; whoever waits for that signal restarts the simulator.
class Runtime final : private runtime::Handoffs
{
public:
  /// Describe the runtime; nothing runs until `start`.
  ///
  /// @param[in] clock the telescope clock; must outlive the runtime.
  /// @param[in] parts what the threads drive; all of it must outlive the runtime.
  /// @param[in] ports where to listen and send.
  Runtime(const Clock& clock, const runtime::TaskParts_t& parts,
          const runtime::RuntimePorts_t& ports);
  Runtime(const Runtime&) = delete;
  Runtime& operator=(const Runtime&) = delete;
  Runtime(Runtime&&) = delete;
  Runtime& operator=(Runtime&&) = delete;
  /// Stops the threads if they still run.
  ~Runtime();

  /// Open the sockets and start the threads. Call once.
  ///
  /// @return nothing, or the socket that could not be opened; no thread starts then.
  [[nodiscard]] std::expected<void, runtime::OpenError_t> start();

  /// Ask the threads to finish their current pass, and wait for them.
  void stop();

  /// @return the TCP port the command channel listens on (0 before `start`).
  [[nodiscard]] uint16_t commandPort() const { return m_loops.commandPort(); }

  /// @return the TCP port the OTA channel listens on (0 before `start`).
  [[nodiscard]] uint16_t otaPort() const { return m_loops.otaPort(); }

  /// @return the TCP port the capture channel listens on (0 before `start`).
  [[nodiscard]] uint16_t capturePort() const { return m_loops.capturePort(); }

private:
  /// The control thread's loop; returns once `m_stopping` is set.
  void runControl();

  /// The OTA thread's loop; returns once `m_stopping` is set or after asking for a reboot.
  void runOta();

  [[nodiscard]] uint64_t nowUs() const override;
  [[nodiscard]] uint32_t freeHeapBytes() const override;
  [[nodiscard]] bool putIntent(const core::Intent_t& intent) override;
  [[nodiscard]] std::optional<core::Intent_t> takeIntent() override;
  void putResult(const core::IntentResult_t& result) override;
  [[nodiscard]] std::optional<core::IntentResult_t> waitResult(uint32_t timeoutMs) override;
  void publishSnapshot(const core::ControlSnapshot_t& snapshot) override;
  void copySnapshot(std::optional<core::ControlSnapshot_t>& snapshot) override;

  const Clock& m_clock;                                                ///< Telescope time.
  runtime::TaskLoops m_loops;                                          ///< What the threads do.
  BoundedQueue<core::Intent_t, runtime::INTENT_QUEUE_DEPTH> m_intents; ///< To the control thread.
  /// To the network thread.
  BoundedQueue<core::IntentResult_t, runtime::RESULT_QUEUE_DEPTH> m_results;
  std::atomic<bool> m_stopping; ///< Set by `stop`; the threads return when they see it.

  std::mutex m_snapshotLock;                          ///< Guards `m_published`.
  std::optional<core::ControlSnapshot_t> m_published; ///< Last tick's snapshot.

  std::thread m_networkThread; ///< Runs the network passes.
  std::thread m_controlThread; ///< Runs `runControl`.
  std::thread m_otaThread;     ///< Runs `runOta`.
  std::thread m_cameraThread;  ///< Runs the camera passes.
};

} // namespace sim
