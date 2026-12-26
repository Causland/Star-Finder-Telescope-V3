/// @file
/// What each of the telescope's tasks does in one pass.

#include "runtime/task_loops.hpp"

#include "core/supervisor/safety_supervisor.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace runtime
{

namespace
{

/// Longest the network task blocks in one pass, in ms: bounds how late the link monitor and
/// output flushing run when nothing arrives.
constexpr int NETWORK_WAIT_MS{10};

/// Event records drained from a detector at a time.
constexpr std::size_t EVENT_BATCH{8};

/// How long the camera task sleeps between steps while the camera is idle, in ms.
constexpr uint32_t CAMERA_IDLE_MS{10};

/// How long the camera task sleeps between steps while live view or a photo runs, in ms: short,
/// so a frame's chunks go out well within the live-view period, but never a spin.
constexpr uint32_t CAMERA_ACTIVE_MS{2};

} // namespace

TaskLoops::TaskLoops(const TaskParts_t& parts, Handoffs& handoffs, const RuntimePorts_t& ports)
    : m_parts{parts}, m_handoffs{handoffs}, m_ports{ports},
      m_network{m_server, parts.dispatcher, parts.config.current().network.linkSilenceTimeoutUs},
      m_publisher{m_server, parts.telemetry, m_sender, parts.config, ports.telemetry},
      m_logPublisher{m_server, m_sender, ports.log}, m_runner{parts.loop}, m_otaServer{parts.ota},
      m_captureServer{m_liveViewSender, ports.liveView}
{
}

std::expected<void, OpenError_t> TaskLoops::open()
{
  const auto failure{[](const char* socket)
                     {
                       return [socket](int error)
                       {
                         return OpenError_t{.socket = socket, .error = error};
                       };
                     }};
  std::expected<void, OpenError_t> opened{
      m_server.listen(m_ports.command).transform_error(failure("command port"))};
  if (opened)
  {
    opened = m_otaServer.listen(m_ports.ota).transform_error(failure("OTA port"));
  }
  if (opened)
  {
    opened = m_captureServer.listen(m_ports.capture).transform_error(failure("capture port"));
  }
  if (opened)
  {
    opened = m_sender.open().transform_error(failure("telemetry socket"));
  }
  if (opened)
  {
    opened = m_liveViewSender.open().transform_error(failure("live-view socket"));
  }
  if (opened)
  {
    m_parts.dispatcher.setOtaPort(otaPort());
    m_parts.camera.setCapturePort(capturePort());
  }
  return opened;
}

uint16_t TaskLoops::commandPort() const
{
  return m_server.port();
}

uint16_t TaskLoops::otaPort() const
{
  return m_otaServer.port();
}

uint16_t TaskLoops::capturePort() const
{
  return m_captureServer.port();
}

/// @details While a request is in flight or a response is still going out, the pass waits on the
/// results rather than the socket, so the result is answered as soon as it arrives; otherwise it
/// waits on the socket and then collects any results without blocking.
void TaskLoops::networkPass()
{
  std::array<core::IntentResult_t, RESULT_QUEUE_DEPTH> results{};
  std::size_t count{};
  uint32_t waitMs{};
  if (m_parts.dispatcher.inFlight() || m_server.sending())
  {
    waitMs = NETWORK_WAIT_MS;
  }
  else
  {
    m_server.wait(NETWORK_WAIT_MS);
  }
  while (count < results.size())
  {
    const std::optional<core::IntentResult_t> result{m_handoffs.waitResult(waitMs)};
    if (!result)
    {
      break;
    }
    results.at(count) = *result;
    ++count;
    waitMs = 0;
  }

  const uint64_t nowUs{m_handoffs.nowUs()};
  if (const std::optional<core::Intent_t> intent{
          m_network.step(nowUs, std::span{results}.first(count))};
      intent && !m_handoffs.putIntent(*intent))
  {
    m_network.busy(nowUs);
  }
  m_link.store(m_network.snapshot().state);
  // The command server is the network task's alone, so its client's address is read here and
  // handed over for the camera task's live view.
  m_captureServer.setLiveViewAddress(m_server.clientAddress());
  m_parts.gps.step(nowUs);
  publishTelemetry(nowUs);
  forwardLogs(nowUs);
}

void TaskLoops::publishTelemetry(uint64_t nowUs)
{
  if (!m_publisher.due(nowUs))
  {
    return;
  }
  m_handoffs.copySnapshot(m_telemetrySnapshot);
  m_publisher.publish(m_telemetrySnapshot, {.link = m_network.snapshot(),
                                            .gps = m_parts.gps.fix(),
                                            .freeHeapBytes = m_handoffs.freeHeapBytes(),
                                            .logLinesDropped = m_parts.forwarder.dropped(),
                                            .ota = m_parts.ota.snapshot(),
                                            .camera = m_parts.camera.snapshot()});
}

/// @details Event lines are formatted here, on the network task, from the compact records the
/// detectors hold; the control tick only records them. Tick events go first, then network ones;
/// the two are not merged by time. The forwarder drains the captured log output itself, on each
/// push and step.
void TaskLoops::forwardLogs(uint64_t nowUs)
{
  if (m_ports.log == 0)
  {
    return; // log output turned off
  }
  const core::LinkState link{m_network.snapshot().state};
  m_parts.networkEvents.observe(nowUs, link, m_parts.gps.fix());
  queueEvents(m_parts.tickEvents);
  queueEvents(m_parts.networkEvents);
  m_parts.forwarder.observeEventDrops(link, m_parts.tickEvents.dropped() +
                                                m_parts.networkEvents.dropped());
  m_parts.forwarder.step(link, m_logPublisher);
}

template <typename Detector>
void TaskLoops::queueEvents(Detector& detector)
{
  std::array<core::EventRecord_t, EVENT_BATCH> batch{};
  std::size_t count{batch.size()};
  while (count == batch.size())
  {
    count = detector.drain(batch);
    for (const core::EventRecord_t& record : std::span{batch}.first(count))
    {
      m_parts.forwarder.push(core::formatEvent(record));
    }
  }
}

void TaskLoops::controlPass(bool overran)
{
  if (overran)
  {
    m_parts.loop.noteOverrun();
  }
  const uint64_t nowUs{m_handoffs.nowUs()};
  const core::LinkState link{m_parts.hooks.beforeTick(nowUs, m_link.load())};
  const bool updateActive{m_parts.ota.tick(nowUs, link)};
  const std::span<const core::IntentResult_t> results{
      m_runner.tick(nowUs, {.link = link, .updateActive = updateActive},
                    [this] { return m_handoffs.takeIntent(); })};
  for (const core::IntentResult_t& result : results)
  {
    if (isNetworkTag(result.tag))
    {
      m_handoffs.putResult(result);
    }
  }
  const core::ControlSnapshot_t& snapshot{m_parts.loop.snapshot()};
  m_handoffs.publishSnapshot(snapshot);
  m_updating.store(snapshot.supervisor.mode == core::Mode::UPDATING);
  m_parts.hooks.ticked(snapshot, results);
}

bool TaskLoops::otaPass(int timeoutMs)
{
  m_otaServer.poll(m_handoffs.nowUs(), timeoutMs);
  return m_parts.ota.rebootRequested();
}

uint32_t TaskLoops::cameraPass()
{
  m_parts.camera.step(m_handoffs.nowUs(), m_updating.load(), m_captureServer);
  const bool idle{m_parts.camera.snapshot().state == core::CameraState::IDLE};
  return idle ? CAMERA_IDLE_MS : CAMERA_ACTIVE_MS;
}

} // namespace runtime
