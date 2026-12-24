/// @file
/// The simulator's execution model: the network loop, the control loop, the OTA channel and the
/// camera on four threads.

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
#include "sim/bounded_queue.hpp"
#include "sim/clock.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <mutex>
#include <optional>
#include <span>
#include <thread>

namespace sim
{

/// What the simulator adds to each control tick. Both methods run on the control thread.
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
  /// @param[in] link the command link's state after the network thread's latest pass.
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

/// Where the runtime listens and sends.
struct RuntimePorts_t
{
  uint16_t command{runtime::COMMAND_PORT};     ///< TCP port of the command channel; 0 picks one.
  uint16_t telemetry{runtime::TELEMETRY_PORT}; ///< UDP port on the client that gets telemetry.
  uint16_t log{runtime::LOG_PORT};             ///< UDP port that gets log lines; 0 turns them off.
  uint16_t ota{runtime::OTA_PORT};             ///< TCP port of the OTA image channel; 0 picks one.
  uint16_t capture{runtime::CAPTURE_PORT};     ///< TCP port of the capture channel; 0 picks one.
  uint16_t liveView{runtime::LIVE_VIEW_PORT};  ///< UDP port on the client that gets live view; 0
                                               ///< turns it off.
};

/// The log forwarding pieces the runtime drives; all must outlive the runtime.
struct LogWiring_t
{
  core::LogForwarder& forwarder;             ///< Queues lines for the client; network thread.
  core::TickEventDetector& tickEvents;       ///< Filled by the control thread's hooks.
  core::NetworkEventDetector& networkEvents; ///< Filled by the network thread.
};

/// Runs the command link, the control loop, the OTA image channel and the camera as one thread
/// each: the host counterpart of `esp32::Runtime`, with the same loops and the same handoffs.
///
/// The network thread runs `runtime::NetworkLoop`, then steps the GPS, sends telemetry, and
/// forwards log lines; the
/// control thread runs the control loop at 100 Hz through `runtime::ControlRunner`. Intents
/// cross to the control thread in one bounded queue and results of network requests come back
/// in another; the link state is an atomic; each tick's snapshot crosses under a mutex.
///
/// The control thread advances the OTA session with `runtime::OtaService::tick` before each
/// tick and reports its failure in the tick's inputs; the OTA thread runs `runtime::OtaServer`.
/// When the session asks for a reboot, the OTA thread waits 200 ms (so the last
/// telemetry and the client's reply go out) and raises `SIGUSR1` in the process; whoever waits
/// for that signal restarts the simulator. Only the OTA thread calls the service's calls that
/// wait behind flash writes.
///
/// The camera thread steps `runtime::CameraRunner` with the supervisor's Updating flag (an
/// atomic the control thread sets after each tick) and `runtime::CaptureServer` as its link.
/// Live view goes from a UDP socket of its own to the command client's address, which the
/// network thread hands to the capture server on every pass.
class Runtime
{
public:
  /// Describe the runtime; nothing runs until `start`.
  ///
  /// @param[in] clock the telescope clock.
  /// @param[in] loop the control loop; used only by the control thread from `start` on.
  /// @param[in] hooks the tick hooks.
  /// @param[in] dispatcher the request handler; used only by the network thread.
  /// @param[in] telemetry paces and builds the telemetry messages; network thread only.
  /// @param[in] config the config store; its boot-time network values are read here, then it is
  ///            used only by the network thread.
  /// @param[in] gps the GPS; used only by the network thread.
  /// @param[in] ota the OTA session; ticked by the control thread, fed by the OTA thread, read
  ///            for telemetry by the network thread.
  /// @param[in] logs the log forwarding pieces; used only by the network thread.
  /// @param[in] camera the camera; stepped by the camera thread, its snapshot read for
  ///            telemetry by the network thread.
  /// @param[in] ports where to listen and send.
  ///
  /// All references must outlive the runtime.
  Runtime(const Clock& clock, core::ControlLoop& loop, ControlHooks& hooks,
          core::CommandDispatcher& dispatcher, core::Telemetry& telemetry,
          core::ConfigStore& config, core::Gps& gps, runtime::OtaService& ota, LogWiring_t logs,
          runtime::CameraRunner& camera, RuntimePorts_t ports);
  Runtime(const Runtime&) = delete;
  Runtime& operator=(const Runtime&) = delete;
  Runtime(Runtime&&) = delete;
  Runtime& operator=(Runtime&&) = delete;
  /// Stops the threads if they still run.
  ~Runtime();

  /// Listen for the command, OTA and capture clients, open the UDP sockets, tell the dispatcher
  /// the OTA port and the camera the capture port, and start the threads. Call once.
  ///
  /// @return nothing, or the `errno` of the failing socket call; no thread starts then.
  [[nodiscard]] std::expected<void, int> start();

  /// Ask the threads to finish their current pass, and wait for them.
  void stop();

  /// @return the TCP port the command channel listens on (0 before `start`).
  [[nodiscard]] uint16_t commandPort() const;

  /// @return the TCP port the OTA channel listens on (0 before `start`).
  [[nodiscard]] uint16_t otaPort() const;

  /// @return the TCP port the capture channel listens on (0 before `start`).
  [[nodiscard]] uint16_t capturePort() const;

private:
  /// Results waiting for the network thread; one request is in flight at a time.
  static constexpr std::size_t RESULT_QUEUE_DEPTH{4};

  /// Intents waiting for the control thread, as on the ESP32.
  static constexpr std::size_t INTENT_QUEUE_DEPTH{16};

  /// The network thread's loop; returns once `m_stopping` is set.
  void runNetwork();

  /// The control thread's loop; returns once `m_stopping` is set.
  void runControl();

  /// The OTA thread's loop; returns once `m_stopping` is set or after asking for a reboot.
  void runOta();

  /// The camera thread's loop; returns once `m_stopping` is set.
  void runCamera();

  /// Send a telemetry message if one is due.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void publishTelemetry(uint64_t nowUs);

  /// Turn detected events into log lines and send the queued lines to the client.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void forwardLogs(uint64_t nowUs);

  const Clock& m_clock;                    ///< Telescope time.
  core::ControlLoop& m_loop;               ///< The control loop; control thread only.
  ControlHooks& m_hooks;                   ///< Tick hooks; control thread only.
  core::CommandDispatcher& m_dispatcher;   ///< Request handling; network thread only.
  core::Gps& m_gps;                        ///< The GPS receiver; network thread only.
  runtime::OtaService& m_ota;              ///< The OTA session; see the class notes.
  LogWiring_t m_logs;                      ///< Log forwarding; network thread only.
  RuntimePorts_t m_ports;                  ///< Where to listen and send.
  runtime::CommandServer m_server;         ///< Socket shell; network thread only.
  runtime::NetworkLoop m_network;          ///< The command link; network thread only.
  runtime::UdpSender m_sender;             ///< UDP socket; network thread only.
  runtime::TelemetryPublisher m_publisher; ///< Telemetry stream; network thread only.
  runtime::LogPublisher m_logPublisher;    ///< Log stream; network thread only.
  runtime::ControlRunner m_runner;         ///< Feeds intents to the loop; control thread only.
  runtime::OtaServer m_otaServer;          ///< OTA socket shell; OTA thread only.
  runtime::CameraRunner& m_camera;         ///< The camera; see the class notes.
  runtime::UdpSender m_liveViewSender;     ///< Live-view socket; camera thread only.
  runtime::CaptureServer m_captureServer;  ///< Camera socket shell; camera thread, but for
                                           ///< `setLiveViewAddress` from the network thread.
  BoundedQueue<core::Intent_t, INTENT_QUEUE_DEPTH> m_intents;         ///< To the control thread.
  BoundedQueue<core::IntentResult_t, RESULT_QUEUE_DEPTH> m_results;   ///< To the network thread.
  std::atomic<core::LinkState> m_link{core::LinkState::DISCONNECTED}; ///< Latest link state.
  std::atomic<bool> m_updating{false}; ///< The last tick's mode was Updating; for the camera.
  std::atomic<bool> m_stopping;        ///< Set by `stop`; the threads return when they see it.

  std::mutex m_snapshotLock;                                  ///< Guards `m_published`.
  std::optional<core::ControlSnapshot_t> m_published;         ///< Last tick's snapshot.
  std::optional<core::ControlSnapshot_t> m_telemetrySnapshot; ///< Network thread's copy.

  std::thread m_networkThread; ///< Runs `runNetwork`.
  std::thread m_controlThread; ///< Runs `runControl`.
  std::thread m_otaThread;     ///< Runs `runOta`.
  std::thread m_cameraThread;  ///< Runs `runCamera`.
};

} // namespace sim
