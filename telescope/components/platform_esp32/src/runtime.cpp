/// @file
/// The ESP32 execution model: the network loop, the OTA channel and the camera on core 0, the
/// control loop on core 1.

#include "esp32/runtime.hpp"

#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/task.h>

#include <array>
#include <cstddef>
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

/// Longest the network task blocks in one pass, in ms: bounds how late the link monitor and
/// output flushing run when nothing arrives.
constexpr int NETWORK_WAIT_MS{10};

/// Event records drained from a detector at a time.
constexpr std::size_t EVENT_BATCH{8};

/// Intents waiting for the control task: room for a burst of trajectory uploads from a local
/// console (one network request is in flight at a time).
constexpr UBaseType_t INTENT_QUEUE_DEPTH{16};

/// Results waiting for the network task. One network request is in flight at a time, so one
/// slot is used; the rest is margin.
constexpr UBaseType_t RESULT_QUEUE_DEPTH{4};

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

/// How long the camera task sleeps between steps while the camera is idle.
constexpr TickType_t CAMERA_IDLE_PERIOD{pdMS_TO_TICKS(10)};

/// How long the camera task sleeps between steps while live view or a photo runs: short, so a
/// frame's chunks go out well within the live-view period, but never a spin.
constexpr TickType_t CAMERA_ACTIVE_PERIOD{pdMS_TO_TICKS(2)};

/// Longest the OTA task blocks on its sockets in one pass, in ms. Data and new connections end
/// the wait at once; this bounds only how late the session's deferred cleanup runs.
constexpr int OTA_WAIT_MS{100};

/// How long the OTA task waits after the session asks for a reboot before restarting, so the
/// telemetry and the reply already due go out first.
constexpr TickType_t REBOOT_DELAY{pdMS_TO_TICKS(200)};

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

/// The telescope clock.
///
/// @return µs since boot.
uint64_t nowUs()
{
  return static_cast<uint64_t>(esp_timer_get_time());
}

} // namespace

Runtime::Runtime(core::ControlLoop& loop, ControlHooks& hooks, core::CommandDispatcher& dispatcher,
                 core::Telemetry& telemetry, core::ConfigStore& config, core::Gps& gps,
                 runtime::OtaService& ota, LogWiring_t logs, runtime::CameraRunner& camera)
    : m_loop{loop}, m_hooks{hooks}, m_dispatcher{dispatcher}, m_gps{gps}, m_ota{ota}, m_logs{logs},
      m_network{m_server, dispatcher, config.current().network.linkSilenceTimeoutUs},
      m_publisher{m_server, telemetry, m_sender, config}, m_logPublisher{m_server, m_sender},
      m_runner{loop}, m_otaServer{ota}, m_camera{camera}, m_captureServer{m_liveViewSender}
{
}

void Runtime::start()
{
  m_intents = xQueueCreate(INTENT_QUEUE_DEPTH, sizeof(core::Intent_t));
  m_results = xQueueCreate(RESULT_QUEUE_DEPTH, sizeof(QueuedResult_t));
  if (m_intents == nullptr || m_results == nullptr)
  {
    ESP_LOGE(TAG, "cannot create the runtime queues");
    std::abort();
  }

  if (const std::expected<void, int> listening{m_server.listen(runtime::COMMAND_PORT)}; !listening)
  {
    ESP_LOGE(TAG, "listen on port %u: %s", static_cast<unsigned>(runtime::COMMAND_PORT),
             std::strerror(listening.error()));
    std::abort();
  }

  if (const std::expected<void, int> listening{m_otaServer.listen(runtime::OTA_PORT)}; !listening)
  {
    ESP_LOGE(TAG, "listen on OTA port %u: %s", static_cast<unsigned>(runtime::OTA_PORT),
             std::strerror(listening.error()));
    std::abort();
  }

  if (const std::expected<void, int> listening{m_captureServer.listen(runtime::CAPTURE_PORT)};
      !listening)
  {
    ESP_LOGE(TAG, "listen on capture port %u: %s", static_cast<unsigned>(runtime::CAPTURE_PORT),
             std::strerror(listening.error()));
    std::abort();
  }

  if (const std::expected<void, int> opened{m_sender.open()}; !opened)
  {
    ESP_LOGE(TAG, "open the UDP socket: %s", std::strerror(opened.error()));
    std::abort();
  }
  if (const std::expected<void, int> opened{m_liveViewSender.open()}; !opened)
  {
    ESP_LOGE(TAG, "open the live-view socket: %s", std::strerror(opened.error()));
    std::abort();
  }
  m_dispatcher.setOtaPort(runtime::OTA_PORT);
  m_camera.setCapturePort(m_captureServer.port());

  const BaseType_t network{xTaskCreatePinnedToCore(&Runtime::networkTask, "network", NETWORK_STACK,
                                                   this, NETWORK_PRIORITY, nullptr, NETWORK_CORE)};
  const BaseType_t control{xTaskCreatePinnedToCore(&Runtime::controlTask, "control", CONTROL_STACK,
                                                   this, CONTROL_PRIORITY, nullptr, CONTROL_CORE)};
  const BaseType_t ota{xTaskCreatePinnedToCore(&Runtime::otaTask, "ota", OTA_STACK, this,
                                               OTA_PRIORITY, nullptr, OTA_CORE)};
  const BaseType_t camera{xTaskCreatePinnedToCore(&Runtime::cameraTask, "camera", CAMERA_STACK,
                                                  this, CAMERA_PRIORITY, nullptr, CAMERA_CORE)};
  if (network != pdPASS || control != pdPASS || ota != pdPASS || camera != pdPASS)
  {
    ESP_LOGE(TAG, "cannot create the runtime tasks");
    std::abort();
  }
  ESP_LOGI(TAG, "listening on port %u, OTA on port %u, capture on port %u",
           static_cast<unsigned>(runtime::COMMAND_PORT), static_cast<unsigned>(runtime::OTA_PORT),
           static_cast<unsigned>(m_captureServer.port()));
}

core::RequestResult Runtime::submit(const core::Intent_t& intent)
{
  if (xQueueSend(m_intents, &intent, 0) != pdTRUE)
  {
    return std::unexpected{core::RejectReason::BUSY};
  }
  return {};
}

void Runtime::networkTask(void* context)
{
  static_cast<Runtime*>(context)->runNetwork();
}

void Runtime::controlTask(void* context)
{
  static_cast<Runtime*>(context)->runControl();
}

void Runtime::otaTask(void* context)
{
  static_cast<Runtime*>(context)->runOta();
}

void Runtime::cameraTask(void* context)
{
  static_cast<Runtime*>(context)->runCamera();
}

/// @details While a request is in flight or a response is still going out, the pass waits on
/// the results queue rather than the socket, so the result is answered as soon as it arrives;
/// otherwise it waits on the socket and then collects any results without blocking. Either
/// wait ends within `NETWORK_WAIT_MS`, so the task never spins.
void Runtime::runNetwork()
{
  std::array<core::IntentResult_t, RESULT_QUEUE_DEPTH> results{};
  QueuedResult_t queued{};
  for (;;)
  {
    std::size_t count{};
    if (m_dispatcher.inFlight() || m_server.sending())
    {
      if (xQueueReceive(m_results, &queued, pdMS_TO_TICKS(NETWORK_WAIT_MS)) == pdTRUE)
      {
        results.at(count) = fromQueued(queued);
        ++count;
      }
    }
    else
    {
      m_server.wait(NETWORK_WAIT_MS);
    }
    while (count < results.size() && xQueueReceive(m_results, &queued, 0) == pdTRUE)
    {
      results.at(count) = fromQueued(queued);
      ++count;
    }

    const uint64_t now{nowUs()};
    if (const std::optional<core::Intent_t> intent{
            m_network.step(now, std::span{results}.first(count))})
    {
      if (xQueueSend(m_intents, &*intent, 0) != pdTRUE)
      {
        m_network.busy(now);
      }
    }
    m_link.store(m_network.snapshot().state);
    // The command server is the network task's alone, so its client's address is read here
    // and handed over for the camera task's live view.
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
  portENTER_CRITICAL(&m_snapshotLock);
  m_telemetrySnapshot = m_published;
  portEXIT_CRITICAL(&m_snapshotLock);
  m_publisher.publish(m_telemetrySnapshot, {.link = m_network.snapshot(),
                                            .gps = m_gps.fix(),
                                            .freeHeapBytes = esp_get_free_heap_size(),
                                            .logLinesDropped = m_logs.forwarder.dropped(),
                                            .ota = m_ota.snapshot(),
                                            .camera = m_camera.snapshot()});
}

/// @details Event lines are formatted here, on the network task, from the compact records the
/// detectors hold; the control tick only records them. Tick events go first, then network ones;
/// the two rings are not merged by time. The captured `esp_log` lines are drained by the
/// forwarder itself on each push and step.
void Runtime::forwardLogs(uint64_t nowUs)
{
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

/// @details A result that does not fit the results queue is dropped. That cannot happen: one
/// network request is in flight at a time, and local results never go to the queue. The snapshot
/// crosses under a spinlock rather than in a queue because it is not trivially copyable; the
/// network task holds the lock only for a copy, so the tick never waits on the network. The OTA
/// session's tick only tries its lock, so the tick never waits behind a flash write either.
void Runtime::runControl()
{
  TickType_t wake{xTaskGetTickCount()};
  for (;;)
  {
    if (xTaskDelayUntil(&wake, CONTROL_PERIOD) == pdFALSE)
    {
      m_loop.noteOverrun();
    }
    const uint64_t now{nowUs()};
    core::TickInputs_t inputs{m_hooks.inputs(now, m_link.load())};
    inputs.updateActive = m_ota.tick(now, inputs.link);
    const std::span<const core::IntentResult_t> results{
        m_runner.tick(now, inputs, [this] { return nextIntent(); })};
    for (const core::IntentResult_t& result : results)
    {
      if (runtime::isNetworkTag(result.tag))
      {
        const QueuedResult_t queued{toQueued(result)};
        (void)xQueueSend(m_results, &queued, 0);
      }
    }
    portENTER_CRITICAL(&m_snapshotLock);
    m_published = m_loop.snapshot();
    portEXIT_CRITICAL(&m_snapshotLock);
    m_updating.store(m_loop.snapshot().supervisor.mode == core::Mode::UPDATING);
    m_hooks.ticked(m_loop.snapshot(), results);
  }
}

/// @details One socket pass, then the reboot check. Both may wait behind a flash write, which is
/// why they run here and nowhere else. Nothing runs after `esp_restart`.
void Runtime::runOta()
{
  for (;;)
  {
    m_otaServer.poll(nowUs(), OTA_WAIT_MS);
    if (m_ota.rebootRequested())
    {
      ESP_LOGI(TAG, "firmware update activated; restarting");
      vTaskDelay(REBOOT_DELAY);
      esp_restart();
    }
  }
}

/// @details One bounded step per pass, with the Updating flag of the last tick. The task sleeps
/// between steps, briefly while the camera has work and longer while it is idle, so it never
/// spins; a step never waits on a socket.
void Runtime::runCamera()
{
  for (;;)
  {
    m_camera.step(nowUs(), m_updating.load(), m_captureServer);
    const bool idle{m_camera.snapshot().state == core::CameraState::IDLE};
    vTaskDelay(idle ? CAMERA_IDLE_PERIOD : CAMERA_ACTIVE_PERIOD);
  }
}

std::optional<core::Intent_t> Runtime::nextIntent()
{
  core::Intent_t intent;
  if (xQueueReceive(m_intents, &intent, 0) != pdTRUE)
  {
    return std::nullopt;
  }
  return intent;
}

} // namespace esp32
