/// @file
/// The ESP32 execution model: the network loop, the OTA channel and the camera on core 0, the
/// control loop on core 1.

#include "esp32/runtime.hpp"

#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/task.h>

#include <cstdlib>
#include <cstring>
#include <expected>
#include <type_traits>

namespace esp32
{

namespace
{

/// Log tag for the runtime.
constexpr const char* TAG{"runtime"};

/// Control loop period: 100 Hz.
constexpr TickType_t CONTROL_PERIOD{pdMS_TO_TICKS(10)};

constexpr BaseType_t CONTROL_CORE{1};       ///< Control task's core.
constexpr UBaseType_t CONTROL_PRIORITY{10}; ///< Control task's priority.
constexpr uint32_t CONTROL_STACK{8192};     ///< Control task's stack, in bytes.
constexpr BaseType_t NETWORK_CORE{0};       ///< Network task's core, beside Wi-Fi and TCP/IP.
constexpr UBaseType_t NETWORK_PRIORITY{5};  ///< Network task's priority, below Wi-Fi and TCP/IP.
/// Network task's stack, in bytes. Requests, responses, and intents pass by value through
/// the network loop and the dispatcher; the measured peak (a `TrajectoryStart` or
/// `TrajectoryAppend` handled) is about 14.5 KiB.
constexpr uint32_t NETWORK_STACK{20480};
constexpr BaseType_t OTA_CORE{0};      ///< OTA task's core, beside the network task.
constexpr UBaseType_t OTA_PRIORITY{4}; ///< OTA task's priority, below the network task.
/// OTA task's stack, in bytes. The server's receive buffer is a member of the runtime, not on
/// the stack; the deepest path is `esp_ota_end` validating the image, then hashing it back
/// from flash, as in ESP-IDF's OTA examples, which give their tasks 8 KiB.
constexpr uint32_t OTA_STACK{8192};

constexpr BaseType_t CAMERA_CORE{0}; ///< Camera task's core, away from the control task.
/// Camera task's priority: below the network (5), OTA (4) and IMU (3) tasks; the camera is the
/// least urgent work, and each step sleeps in its SPI and I2C transfers.
constexpr UBaseType_t CAMERA_PRIORITY{2};
/// Camera task's stack, in bytes. The service's frame buffers and the driver's DMA buffer are
/// members of static objects, not on the stack; the deepest path is a driver error logged
/// from inside a step.
constexpr uint32_t CAMERA_STACK{6144};

/// Longest the OTA task blocks on its sockets in one pass, in ms. Data and new connections end
/// the wait at once; this bounds only how late the session's deferred cleanup runs.
constexpr int OTA_WAIT_MS{100};

/// A result as it crosses the results queue. FreeRTOS queues copy bytes, and
/// `core::IntentResult_t` holds a `std::expected`, which is not trivially copyable.
struct QueuedResult_t
{
  uint32_t tag{};                                      ///< The intent's tag.
  bool accepted{};                                     ///< The intent was accepted.
  core::RejectReason reason{core::RejectReason::BUSY}; ///< Refusal reason, if not accepted.
  uint64_t nowUs{};                                    ///< The deciding tick's time, in µs.
};

// FreeRTOS queues copy bytes.
static_assert(std::is_trivially_copyable_v<core::Intent_t>);
static_assert(std::is_trivially_copyable_v<QueuedResult_t>);

/// @param[in] result a tick's result.
/// @return the result in queue form.
QueuedResult_t toQueued(const core::IntentResult_t& result)
{
  return {.tag = result.tag,
          .accepted = result.result.has_value(),
          .reason = result.result ? core::RejectReason::BUSY : result.result.error(),
          .nowUs = result.nowUs};
}

/// @param[in] queued a result in queue form.
/// @return the tick's result.
core::IntentResult_t fromQueued(const QueuedResult_t& queued)
{
  core::IntentResult_t result{.tag = queued.tag, .result = {}, .nowUs = queued.nowUs};
  if (!queued.accepted)
  {
    result.result = std::unexpected{queued.reason};
  }
  return result;
}

} // namespace

Runtime::Runtime(const runtime::TaskParts_t& parts) : m_loops{parts, *this, {}} {}

void Runtime::start()
{
  m_intents = xQueueCreate(runtime::INTENT_QUEUE_DEPTH, sizeof(core::Intent_t));
  m_results = xQueueCreate(runtime::RESULT_QUEUE_DEPTH, sizeof(QueuedResult_t));
  if (m_intents == nullptr || m_results == nullptr)
  {
    ESP_LOGE(TAG, "cannot create the runtime queues");
    std::abort();
  }

  if (const std::expected<void, runtime::OpenError_t> opened{m_loops.open()}; !opened)
  {
    ESP_LOGE(TAG, "cannot open the %s: %s", opened.error().socket,
             std::strerror(opened.error().error));
    std::abort();
  }

  const BaseType_t network{xTaskCreatePinnedToCore(&Runtime::task<&Runtime::runNetwork>, "network",
                                                   NETWORK_STACK, this, NETWORK_PRIORITY, nullptr,
                                                   NETWORK_CORE)};
  const BaseType_t control{xTaskCreatePinnedToCore(&Runtime::task<&Runtime::runControl>, "control",
                                                   CONTROL_STACK, this, CONTROL_PRIORITY, nullptr,
                                                   CONTROL_CORE)};
  const BaseType_t ota{xTaskCreatePinnedToCore(&Runtime::task<&Runtime::runOta>, "ota", OTA_STACK,
                                               this, OTA_PRIORITY, nullptr, OTA_CORE)};
  const BaseType_t camera{xTaskCreatePinnedToCore(&Runtime::task<&Runtime::runCamera>, "camera",
                                                  CAMERA_STACK, this, CAMERA_PRIORITY, nullptr,
                                                  CAMERA_CORE)};
  if (network != pdPASS || control != pdPASS || ota != pdPASS || camera != pdPASS)
  {
    ESP_LOGE(TAG, "cannot create the runtime tasks");
    std::abort();
  }
  ESP_LOGI(TAG, "listening on port %u, OTA on port %u, capture on port %u",
           static_cast<unsigned>(m_loops.commandPort()), static_cast<unsigned>(m_loops.otaPort()),
           static_cast<unsigned>(m_loops.capturePort()));
}

core::RequestResult Runtime::submit(const core::Intent_t& intent)
{
  if (!putIntent(intent))
  {
    return std::unexpected{core::RejectReason::BUSY};
  }
  return {};
}

template <void (Runtime::*RUN)()>
void Runtime::task(void* context)
{
  (static_cast<Runtime*>(context)->*RUN)();
}

// cppcheck-suppress unusedFunction ; `start` passes it to `task` as a template argument.
void Runtime::runNetwork()
{
  for (;;)
  {
    m_loops.networkPass();
  }
}

// cppcheck-suppress unusedFunction ; `start` passes it to `task` as a template argument.
void Runtime::runControl()
{
  TickType_t wake{xTaskGetTickCount()};
  for (;;)
  {
    const bool overran{xTaskDelayUntil(&wake, CONTROL_PERIOD) == pdFALSE};
    m_loops.controlPass(overran);
  }
}

/// @details Nothing runs after `esp_restart`.
// cppcheck-suppress unusedFunction ; `start` passes it to `task` as a template argument.
void Runtime::runOta()
{
  for (;;)
  {
    if (m_loops.otaPass(OTA_WAIT_MS))
    {
      ESP_LOGI(TAG, "firmware update activated; restarting");
      vTaskDelay(pdMS_TO_TICKS(runtime::REBOOT_DELAY_MS));
      esp_restart();
    }
  }
}

// cppcheck-suppress unusedFunction ; `start` passes it to `task` as a template argument.
void Runtime::runCamera()
{
  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(m_loops.cameraPass()));
  }
}

uint64_t Runtime::nowUs() const
{
  return static_cast<uint64_t>(esp_timer_get_time());
}

uint32_t Runtime::freeHeapBytes() const
{
  return esp_get_free_heap_size();
}

bool Runtime::putIntent(const core::Intent_t& intent)
{
  return xQueueSend(m_intents, &intent, 0) == pdTRUE;
}

std::optional<core::Intent_t> Runtime::takeIntent()
{
  core::Intent_t intent;
  if (xQueueReceive(m_intents, &intent, 0) != pdTRUE)
  {
    return std::nullopt;
  }
  return intent;
}

void Runtime::putResult(const core::IntentResult_t& result)
{
  const QueuedResult_t queued{toQueued(result)};
  (void)xQueueSend(m_results, &queued, 0);
}

std::optional<core::IntentResult_t> Runtime::waitResult(uint32_t timeoutMs)
{
  QueuedResult_t queued{};
  if (xQueueReceive(m_results, &queued, pdMS_TO_TICKS(timeoutMs)) != pdTRUE)
  {
    return std::nullopt;
  }
  return fromQueued(queued);
}

/// @details The snapshot crosses under a spinlock rather than in a queue because it is not
/// trivially copyable. The lock is held only for a copy, so the tick never waits on the network.
void Runtime::publishSnapshot(const core::ControlSnapshot_t& snapshot)
{
  portENTER_CRITICAL(&m_snapshotLock);
  m_published = snapshot;
  portEXIT_CRITICAL(&m_snapshotLock);
}

void Runtime::copySnapshot(std::optional<core::ControlSnapshot_t>& snapshot)
{
  portENTER_CRITICAL(&m_snapshotLock);
  snapshot = m_published;
  portEXIT_CRITICAL(&m_snapshotLock);
}

} // namespace esp32
