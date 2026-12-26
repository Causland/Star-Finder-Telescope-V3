/// @file
/// The ESP32 execution model: the network loop, the OTA channel and the camera on core 0, the
/// control loop on core 1.

#pragma once

#include "core/control/control_loop.hpp"
#include "core/reject_reason.hpp"
#include "runtime/task_loops.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include <cstdint>
#include <optional>

namespace esp32
{

/// Runs `runtime::TaskLoops` as FreeRTOS tasks: the command link, the control loop, the OTA image
/// channel and the camera.
///
/// The control task (core 1) ticks at 100 Hz. The network task (core 0), the OTA task and the
/// camera task (both core 0, below the network task) run their passes back to back. Intents cross
/// to the control task in one FreeRTOS queue, results of network requests cross back in another,
/// and each tick's snapshot crosses under a spinlock. When an update asks for a reboot, the OTA
/// task waits (`runtime::REBOOT_DELAY_MS`) and restarts the chip. The runtime holds the socket
/// buffers, so give it static storage.
class Runtime final : private runtime::Handoffs
{
public:
  /// Describe the runtime; nothing runs until `start`.
  ///
  /// @param[in] parts what the tasks drive; all of it must outlive the runtime.
  explicit Runtime(const runtime::TaskParts_t& parts);
  Runtime(const Runtime&) = delete;
  Runtime& operator=(const Runtime&) = delete;
  Runtime(Runtime&&) = delete;
  Runtime& operator=(Runtime&&) = delete;
  ~Runtime() = default;

  /// Create the queues, open the sockets on the default ports, and start the tasks. Call once,
  /// after `startWifiAp`; aborts on any error. The runtime then runs until an update restarts the
  /// chip.
  void start();

  /// Queue a local intent for the control task. Callable from any task once `start` has
  /// returned; never blocks.
  ///
  /// @param[in] intent the intent; its tag must be at least `runtime::LOCAL_TAG_BASE`, so its
  ///            result is not sent to the network task.
  ///
  /// @return accepted when queued; `BUSY` when the queue is full.
  [[nodiscard]] core::RequestResult submit(const core::Intent_t& intent);

private:
  /// FreeRTOS entry point of a task.
  ///
  /// @tparam RUN the task's loop; never returns.
  /// @param[in] context the runtime.
  template <void (Runtime::*RUN)()>
  static void task(void* context);

  /// The network task's loop; never returns.
  [[noreturn]] void runNetwork();

  /// The control task's loop; never returns.
  [[noreturn]] void runControl();

  /// The OTA task's loop; never returns: it ends by restarting the chip.
  [[noreturn]] void runOta();

  /// The camera task's loop; never returns.
  [[noreturn]] void runCamera();

  [[nodiscard]] uint64_t nowUs() const override;
  [[nodiscard]] uint32_t freeHeapBytes() const override;
  [[nodiscard]] bool putIntent(const core::Intent_t& intent) override;
  [[nodiscard]] std::optional<core::Intent_t> takeIntent() override;
  void putResult(const core::IntentResult_t& result) override;
  [[nodiscard]] std::optional<core::IntentResult_t> waitResult(uint32_t timeoutMs) override;
  void publishSnapshot(const core::ControlSnapshot_t& snapshot) override;
  void copySnapshot(std::optional<core::ControlSnapshot_t>& snapshot) override;

  runtime::TaskLoops m_loops; ///< What the tasks do.
  QueueHandle_t m_intents{};  ///< Intents to the control task.
  QueueHandle_t m_results{};  ///< Results of network requests to the network task.

  portMUX_TYPE m_snapshotLock = portMUX_INITIALIZER_UNLOCKED; ///< Guards `m_published`.
  std::optional<core::ControlSnapshot_t> m_published;         ///< Last tick's snapshot.
};

} // namespace esp32
