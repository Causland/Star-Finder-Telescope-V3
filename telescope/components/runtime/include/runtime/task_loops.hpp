/// @file
/// What each of the telescope's tasks does in one pass, on any platform.

#pragma once

#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/gps/gps.hpp"
#include "core/link_state.hpp"
#include "core/log/event_logger.hpp"
#include "core/log/log_forwarder.hpp"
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

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace runtime
{

/// Intents that can wait for the control task. The bench console sends a whole trajectory at once
/// (up to 8 appends, an abort and a start); the network has one request in flight at a time.
inline constexpr std::size_t INTENT_QUEUE_DEPTH{16};

/// Results that can wait for the network task. One network request is in flight at a time, so
/// one slot is used; the rest is margin.
inline constexpr std::size_t RESULT_QUEUE_DEPTH{4};

/// How long the OTA task waits after the session asks for a reboot before restarting, in ms, so
/// the telemetry and the reply already due go out first.
inline constexpr uint32_t REBOOT_DELAY_MS{200};

/// What the application adds to each control tick. Both methods run on the control task.
class ControlHooks
{
public:
  ControlHooks() = default;
  ControlHooks(const ControlHooks&) = delete;
  ControlHooks& operator=(const ControlHooks&) = delete;
  ControlHooks(ControlHooks&&) = delete;
  ControlHooks& operator=(ControlHooks&&) = delete;

  /// Called before each tick, to choose the link state it sees.
  ///
  /// @param[in] nowUs the tick's time, in µs.
  /// @param[in] link the command link's state after the network task's latest pass.
  ///
  /// @return the link state for the tick; `link` unless the application overrides it.
  virtual core::LinkState beforeTick(uint64_t nowUs, core::LinkState link) = 0;

  /// Observe a finished tick.
  ///
  /// @param[in] snapshot the snapshot the tick published.
  /// @param[in] results the tick's results, local and network alike.
  virtual void ticked(const core::ControlSnapshot_t& snapshot,
                      std::span<const core::IntentResult_t> results) = 0;

protected:
  ~ControlHooks() = default;
};

/// The parts the tasks drive. All must outlive the task loops, and each is used only by the task
/// named here.
struct TaskParts_t
{
  core::ControlLoop& loop;                   ///< The control loop; control task.
  ControlHooks& hooks;                       ///< The application's tick hooks; control task.
  core::CommandDispatcher& dispatcher;       ///< Handles requests; network task.
  core::Telemetry& telemetry;                ///< Paces and builds telemetry; network task.
  core::ConfigStore& config;                 ///< Read at construction, then network task.
  core::Gps& gps;                            ///< The GPS receiver; network task.
  OtaService& ota;                           ///< The update session; any task.
  core::LogForwarder& forwarder;             ///< Queues log lines for the client; network task.
  core::TickEventDetector& tickEvents;       ///< Filled by the hooks; drained by the network task.
  core::NetworkEventDetector& networkEvents; ///< Network task.
  CameraRunner& camera;                      ///< The camera; any task.
};

/// Where the tasks listen and send.
struct RuntimePorts_t
{
  uint16_t command{COMMAND_PORT};     ///< TCP port of the command channel; 0 picks one.
  uint16_t telemetry{TELEMETRY_PORT}; ///< UDP port on the client that gets telemetry.
  uint16_t log{LOG_PORT};             ///< UDP port that gets log lines; 0 turns them off.
  uint16_t ota{OTA_PORT};             ///< TCP port of the OTA image channel; 0 picks one.
  uint16_t capture{CAPTURE_PORT};     ///< TCP port of the capture channel; 0 picks one.
  uint16_t liveView{LIVE_VIEW_PORT};  ///< UDP port on the client that gets live view; 0 turns it
                                      ///< off.
};

/// A socket that could not be opened.
struct OpenError_t
{
  const char* socket; ///< Which one, for a log line.
  int error;          ///< The `errno` of the failing call.
};

/// What the task loops need from the platform: its clock, and what crosses between tasks.
///
/// Each handoff is safe between the two tasks named. Only `waitResult` may block.
class Handoffs
{
public:
  Handoffs() = default;
  Handoffs(const Handoffs&) = delete;
  Handoffs& operator=(const Handoffs&) = delete;
  Handoffs(Handoffs&&) = delete;
  Handoffs& operator=(Handoffs&&) = delete;

  /// Get the telescope time; any task.
  ///
  /// @return µs since boot.
  [[nodiscard]] virtual uint64_t nowUs() const = 0;

  /// Get the free heap, for telemetry; network task.
  ///
  /// @return bytes, or 0 where there is no fixed heap to measure.
  [[nodiscard]] virtual uint32_t freeHeapBytes() const = 0;

  /// Queue an intent for the control task.
  ///
  /// @param[in] intent the intent.
  ///
  /// @return false if the queue is full.
  [[nodiscard]] virtual bool putIntent(const core::Intent_t& intent) = 0;

  /// Take the oldest waiting intent; control task.
  ///
  /// @return the intent, or none.
  [[nodiscard]] virtual std::optional<core::Intent_t> takeIntent() = 0;

  /// Queue a result for the network task. Dropped if the queue is full, which cannot happen: one
  /// network request is in flight at a time.
  ///
  /// @param[in] result the result.
  virtual void putResult(const core::IntentResult_t& result) = 0;

  /// Take the oldest waiting result; network task.
  ///
  /// @param[in] timeoutMs longest wait for one, in ms; 0 does not wait.
  ///
  /// @return the result, or none.
  [[nodiscard]] virtual std::optional<core::IntentResult_t> waitResult(uint32_t timeoutMs) = 0;

  /// Replace the published snapshot; control task.
  ///
  /// @param[in] snapshot the finished tick's snapshot.
  virtual void publishSnapshot(const core::ControlSnapshot_t& snapshot) = 0;

  /// Copy the published snapshot; network task. Holds up a concurrent `publishSnapshot` only for
  /// the copy.
  ///
  /// @param[out] snapshot the last tick's snapshot, or none before the first.
  virtual void copySnapshot(std::optional<core::ControlSnapshot_t>& snapshot) = 0;

protected:
  ~Handoffs() = default;
};

/// One pass of each of the telescope's four tasks: network, control, OTA and camera.
///
/// @details
/// The platform runs each pass in a loop on a task of its own and provides the handoffs between
/// them, so every platform runs the same code in the same order. Each pass's method, and the
/// members it uses, belong to one task. Holds the socket buffers, so give it static storage on a
/// small target; no heap.
///
/// The network pass runs `NetworkLoop`, steps the GPS, sends telemetry, and forwards log lines.
/// The control pass runs one tick through `ControlRunner`. Intents cross to the control task and
/// results of network requests cross back through the handoffs; the link state is an atomic.
///
/// The control pass advances the OTA session with `OtaService::tick`, which never waits behind a
/// flash write. The OTA pass is the only one to call what does. The camera pass gives the camera
/// the supervisor's Updating flag of the last tick, and is the only one to touch the sensor. Live
/// view goes to the command client's address, which the network pass hands to the capture server.
class TaskLoops
{
public:
  /// Nothing is opened until `open`.
  ///
  /// @param[in] parts the parts to drive; the config's boot-time network values are read here.
  /// @param[in] handoffs the platform's handoffs; must outlive this.
  /// @param[in] ports where to listen and send.
  TaskLoops(const TaskParts_t& parts, Handoffs& handoffs, const RuntimePorts_t& ports);

  /// Listen for the command, OTA and capture clients, open the UDP sockets, and tell the
  /// dispatcher the OTA port and the camera the capture port. Call once, before any pass.
  ///
  /// @return nothing, or the socket that could not be opened.
  [[nodiscard]] std::expected<void, OpenError_t> open();

  /// @return the TCP port the command channel listens on (0 before `open`).
  [[nodiscard]] uint16_t commandPort() const;

  /// @return the TCP port the OTA channel listens on (0 before `open`).
  [[nodiscard]] uint16_t otaPort() const;

  /// @return the TCP port the capture channel listens on (0 before `open`).
  [[nodiscard]] uint16_t capturePort() const;

  /// The network task's pass. Blocks up to 10 ms, waiting for work, so a loop of it never spins.
  void networkPass();

  /// The control task's pass: one tick. The platform calls it every control period.
  ///
  /// @param[in] overran the tick starts late: the last one ran past its period.
  void controlPass(bool overran);

  /// The OTA task's pass. May wait behind flash writes.
  ///
  /// @param[in] timeoutMs longest wait for socket activity, in ms.
  ///
  /// @return true once a verified image was activated: the platform must restart after
  ///         `REBOOT_DELAY_MS`.
  [[nodiscard]] bool otaPass(int timeoutMs);

  /// The camera task's pass: one bounded step. Never waits on a socket.
  ///
  /// @return how long to sleep before the next, in ms.
  [[nodiscard]] uint32_t cameraPass();

private:
  /// Send a telemetry message if one is due.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void publishTelemetry(uint64_t nowUs);

  /// Turn detected events into log lines, queue them with the captured ones, and send what the
  /// forwarder allows to the client.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void forwardLogs(uint64_t nowUs);

  /// Format a detector's recorded events and queue them.
  ///
  /// @tparam Detector `core::TickEventDetector` or `core::NetworkEventDetector`.
  /// @param[in,out] detector the detector to drain.
  template <typename Detector>
  void queueEvents(Detector& detector);

  TaskParts_t m_parts;            ///< The parts driven.
  Handoffs& m_handoffs;           ///< The platform's.
  RuntimePorts_t m_ports;         ///< Where to listen and send.
  CommandServer m_server;         ///< Command socket shell; network task only.
  NetworkLoop m_network;          ///< The command link; network task only.
  UdpSender m_sender;             ///< Telemetry and log socket; network task only.
  TelemetryPublisher m_publisher; ///< Telemetry stream; network task only.
  LogPublisher m_logPublisher;    ///< Log stream; network task only.
  ControlRunner m_runner;         ///< Feeds intents to the loop; control task only.
  OtaServer m_otaServer;          ///< OTA socket shell; OTA task only.
  UdpSender m_liveViewSender;     ///< Live-view socket; camera task only.
  CaptureServer m_captureServer;  ///< Camera socket shell; camera task, but for
                                  ///< `setLiveViewAddress` from the network task.
  std::atomic<core::LinkState> m_link{core::LinkState::DISCONNECTED}; ///< Latest link state.
  std::atomic<bool> m_updating{false}; ///< The last tick's mode was Updating; for the camera.
  /// The network task's copy of the published snapshot; a member to keep it off that task's stack.
  std::optional<core::ControlSnapshot_t> m_telemetrySnapshot;
};

} // namespace runtime
