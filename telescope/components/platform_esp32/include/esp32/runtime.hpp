/// @file
/// The ESP32 execution model: the network loop, the OTA channel and the camera on core 0, the
/// control loop on core 1.

#pragma once

#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/gps/gps.hpp"
#include "core/link_state.hpp"
#include "core/log/event_logger.hpp"
#include "core/log/log_forwarder.hpp"
#include "core/reject_reason.hpp"
#include "core/telemetry/telemetry.hpp"
#include "runtime/camera_runner.hpp"
#include "runtime/capture_server.hpp"
#include "runtime/command_server.hpp"
#include "runtime/control_runner.hpp"
#include "runtime/log_publisher.hpp"
#include "runtime/network_loop.hpp"
#include "runtime/ota_server.hpp"
#include "runtime/ota_service.hpp"
#include "runtime/telemetry_publisher.hpp"
#include "runtime/udp_sender.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include <atomic>
#include <cstdint>
#include <optional>
#include <span>

namespace esp32
{

/// What the application adds to each control tick. Both methods run on the control task.
class ControlHooks
{
public:
  ControlHooks() = default;
  ControlHooks(const ControlHooks&) = delete;
  ControlHooks& operator=(const ControlHooks&) = delete;
  ControlHooks(ControlHooks&&) = delete;
  ControlHooks& operator=(ControlHooks&&) = delete;

  /// Gather this tick's inputs from outside the tick.
  ///
  /// @param[in] nowUs the tick's time, in µs.
  /// @param[in] link the command link's state after the network task's latest pass.
  ///
  /// @return the tick's inputs.
  virtual core::TickInputs_t inputs(uint64_t nowUs, core::LinkState link) = 0;

  /// Observe a finished tick.
  ///
  /// @param[in] snapshot the snapshot the tick published.
  /// @param[in] results the tick's results, local and network alike.
  virtual void ticked(const core::ControlSnapshot_t& snapshot,
                      std::span<const core::IntentResult_t> results) = 0;

protected:
  ~ControlHooks() = default;
};

/// The log forwarding pieces the runtime drives; all must outlive the runtime.
struct LogWiring_t
{
  core::LogForwarder& forwarder;             ///< Queues lines for the client; network task.
  core::TickEventDetector& tickEvents;       ///< Filled by the control task's hooks.
  core::NetworkEventDetector& networkEvents; ///< Filled by the network task.
};

/// Runs the command link, the control loop, the OTA image channel and the camera as FreeRTOS
/// tasks.
///
/// The network task (core 0) runs `runtime::NetworkLoop`; the control task (core 1) runs the
/// control loop at 100 Hz through `runtime::ControlRunner`. Intents cross to the control task
/// in one queue, results of network requests cross back in another, and the link state is an
/// atomic the control task reads each tick. Each tick's snapshot crosses to the network task
/// under a spinlock; after each network pass that task reads the GPS and sends telemetry. The
/// runtime holds the socket buffers, so give it static storage.
///
/// The control task advances the OTA session with `runtime::OtaService::tick` before each tick
/// and reports its failure in the tick's inputs; the network task reads only the service's
/// `snapshot` for telemetry. The OTA task (core 0, below the network task) runs
/// `runtime::OtaServer` and is the only task that calls the service's calls that wait behind
/// flash writes. When the session asks for a reboot, the OTA task waits 200 ms (so the last
/// telemetry and the client's reply go out) and restarts the chip.
///
/// The camera task (core 0, below the network, OTA and IMU tasks) steps `runtime::CameraRunner`
/// with the supervisor's Updating flag (an atomic the control task sets after each tick) and
/// `runtime::CaptureServer` as its link; it is the only task that touches the camera sensor
/// once started. Live view goes from a UDP socket of its own to the command client's address,
/// which the network task hands to the capture server on every pass. The network task reads
/// only the runner's snapshot for telemetry; the dispatcher's camera requests take the
/// runner's lock, which a camera step holds for one bounded step.
class Runtime
{
public:
  /// Describe the runtime; nothing runs until `start`.
  ///
  /// @param[in] loop the control loop; used only by the control task from `start` on.
  /// @param[in] hooks the application's tick hooks.
  /// @param[in] dispatcher the request handler; used only by the network task.
  /// @param[in] telemetry paces and builds the telemetry messages; used only by the network
  ///            task.
  /// @param[in] config the config store; its boot-time network values are read here, then it
  ///            is used only by the network task.
  /// @param[in] gps the GPS; used only by the network task.
  /// @param[in] ota the OTA session; ticked by the control task, fed by the OTA task, read for
  ///            telemetry by the network task.
  /// @param[in] logs the log forwarding pieces; used only by the network task, except that the
  ///            control task's hooks fill `tickEvents`.
  /// @param[in] camera the camera; stepped by the camera task, its snapshot read for telemetry
  ///            by the network task.
  ///
  /// All of them must outlive the runtime.
  Runtime(core::ControlLoop& loop, ControlHooks& hooks, core::CommandDispatcher& dispatcher,
          core::Telemetry& telemetry, core::ConfigStore& config, core::Gps& gps,
          runtime::OtaService& ota, LogWiring_t logs, runtime::CameraRunner& camera);
  Runtime(const Runtime&) = delete;
  Runtime& operator=(const Runtime&) = delete;
  Runtime(Runtime&&) = delete;
  Runtime& operator=(Runtime&&) = delete;
  ~Runtime() = default;

  /// Create the queues, listen on `runtime::COMMAND_PORT`, `runtime::OTA_PORT` and
  /// `runtime::CAPTURE_PORT`, open the UDP sockets, tell the dispatcher the OTA port and the
  /// camera the capture port, and start the tasks. Call once, after
  /// `startWifiAp`; aborts on any error. The runtime then runs until an update restarts the chip.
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
  /// FreeRTOS entry point of the network task.
  ///
  /// @param[in] context the runtime.
  static void networkTask(void* context);

  /// FreeRTOS entry point of the control task.
  ///
  /// @param[in] context the runtime.
  static void controlTask(void* context);

  /// The network task's loop; never returns.
  [[noreturn]] void runNetwork();

  /// The control task's loop; never returns.
  [[noreturn]] void runControl();

  /// FreeRTOS entry point of the OTA task.
  ///
  /// @param[in] context the runtime.
  static void otaTask(void* context);

  /// The OTA task's loop; never returns: it ends by restarting the chip.
  [[noreturn]] void runOta();

  /// FreeRTOS entry point of the camera task.
  ///
  /// @param[in] context the runtime.
  static void cameraTask(void* context);

  /// The camera task's loop; never returns.
  [[noreturn]] void runCamera();

  /// Send a telemetry message if one is due.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void publishTelemetry(uint64_t nowUs);

  /// Format the events the detectors recorded, queue them with the captured log lines, and send
  /// what the forwarder allows to the command client. The tick never waits on any of it.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void forwardLogs(uint64_t nowUs);

  /// Take the next waiting intent, without blocking.
  ///
  /// @return the intent, or none.
  std::optional<core::Intent_t> nextIntent();

  core::ControlLoop& m_loop;               ///< The control loop; control task only.
  ControlHooks& m_hooks;                   ///< Tick hooks; control task only.
  core::CommandDispatcher& m_dispatcher;   ///< Request handling; network task only.
  core::Gps& m_gps;                        ///< The GPS receiver; network task only.
  runtime::OtaService& m_ota;              ///< The OTA session; see the class notes.
  LogWiring_t m_logs;                      ///< Log forwarding; network task only.
  runtime::CommandServer m_server;         ///< Socket shell; network task only.
  runtime::NetworkLoop m_network;          ///< The command link; network task only.
  runtime::UdpSender m_sender;             ///< UDP socket; network task only.
  runtime::TelemetryPublisher m_publisher; ///< Telemetry stream; network task only.
  runtime::LogPublisher m_logPublisher;    ///< Log stream; network task only.
  runtime::ControlRunner m_runner;         ///< Feeds intents to the loop; control task only.
  runtime::OtaServer m_otaServer;          ///< OTA socket shell; OTA task only.
  runtime::CameraRunner& m_camera;         ///< The camera; see the class notes.
  runtime::UdpSender m_liveViewSender;     ///< Live-view socket; camera task only.
  runtime::CaptureServer m_captureServer;  ///< Camera socket shell; camera task, but for
                                           ///< `setLiveViewAddress` from the network task.
  QueueHandle_t m_intents{};               ///< Intents to the control task.
  QueueHandle_t m_results{};               ///< Results of network requests to the network task.
  std::atomic<core::LinkState> m_link{core::LinkState::DISCONNECTED}; ///< Latest link state.
  std::atomic<bool> m_updating{false}; ///< The last tick's mode was Updating; for the camera.

  portMUX_TYPE m_snapshotLock = portMUX_INITIALIZER_UNLOCKED; ///< Guards `m_published`.
  std::optional<core::ControlSnapshot_t> m_published;         ///< Last tick's snapshot.
  /// The network task's copy of `m_published`; a member to keep it off that task's stack.
  std::optional<core::ControlSnapshot_t> m_telemetrySnapshot;
};

} // namespace esp32
