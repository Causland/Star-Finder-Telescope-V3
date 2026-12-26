/// @file
/// One control tick: intents, inputs, supervisor, decisions, targets, shaping, axes, snapshots.

#include "core/control/control_loop.hpp"

#include "core/axis/axis.hpp"
#include "core/axis_id.hpp"
#include "core/az_el.hpp"
#include "core/imu/imu.hpp"
#include "core/permit.hpp"
#include "core/setpoint/setpoint.hpp"
#include "core/setpoint/shaper.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/trajectory/trajectory_executor.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <type_traits>
#include <variant>

namespace core
{
namespace
{
/// The supervisor request an intent needs, or none for a single-owner intent.
///
/// @param[in] body the intent.
///
/// @return the request, or none.
std::optional<SupervisorRequest> requestFor(const IntentBody& body)
{
  return std::visit(
      []<typename Intent>(const Intent& /*intent*/) -> std::optional<SupervisorRequest>
      {
        if constexpr (std::is_same_v<Intent, StartTrajectoryIntent_t>)
        {
          return SupervisorRequest::START_TRAJECTORY;
        }
        else if constexpr (std::is_same_v<Intent, AbortTrajectoryIntent_t>)
        {
          return SupervisorRequest::ABORT_TRAJECTORY;
        }
        else if constexpr (std::is_same_v<Intent, ManualMoveIntent_t>)
        {
          return SupervisorRequest::ENTER_MANUAL;
        }
        else if constexpr (std::is_same_v<Intent, StopManualIntent_t>)
        {
          return SupervisorRequest::STOP_MANUAL;
        }
        else if constexpr (std::is_same_v<Intent, FocusIntent_t>)
        {
          return SupervisorRequest::FOCUS_MOVE;
        }
        else if constexpr (std::is_same_v<Intent, ClearFaultIntent_t>)
        {
          return SupervisorRequest::CLEAR_FAULT;
        }
        else if constexpr (std::is_same_v<Intent, SaveConfigIntent_t>)
        {
          return SupervisorRequest::CONFIG_SAVE;
        }
        else if constexpr (std::is_same_v<Intent, BeginUpdateIntent_t>)
        {
          return SupervisorRequest::BEGIN_UPDATE;
        }
        else
        {
          // A new intent type must be added above, or listed here if it has a single owner.
          static_assert(std::is_same_v<Intent, TrajectoryAppendIntent_t> ||
                        std::is_same_v<Intent, ApplyConfigIntent_t>);
          return std::nullopt;
        }
      },
      body);
}

/// An axis's current position for a manual rate: the previous tick's shaped position, or
/// the measured angle while its shaper is idle.
///
/// @param[in] shaped the previous tick's shaper output.
/// @param[in] measuredDeg this tick's measured angle, in degrees.
///
/// @return the position, in degrees.
double positionOf(const ShaperOutput_t& shaped, double measuredDeg)
{
  return shaped.setpoint ? shaped.setpoint->positionDeg : measuredDeg;
}
} // namespace

ControlLoop::ControlLoop(const ControlLoopConfig_t& config, const ControlLoopHardware& hardware)
    : m_supervisor{config.supervisor}, m_imu{config.imu},
      m_shapers{Shaper{config.shapers.at(AZ)}, Shaper{config.shapers.at(EL)},
                Shaper{config.shapers.at(FOCUS)}},
      m_axes{Axis{config.axes.at(AZ), hardware.az.capture, hardware.az.pwm},
             Axis{config.axes.at(EL), hardware.el.capture, hardware.el.pwm},
             Axis{config.axes.at(FOCUS), hardware.focus.capture, hardware.focus.pwm}},
      m_elLow{hardware.elLow}, m_elHigh{hardware.elHigh}, m_focusLow{hardware.focusLow},
      m_focusHigh{hardware.focusHigh}, m_imuSensor{hardware.imu}, m_ota{hardware.ota}
{
}

RequestResult ControlLoop::submit(const Intent_t& intent)
{
  if (m_queued == INTENT_QUEUE_CAPACITY)
  {
    return std::unexpected{RejectReason::BUSY};
  }
  m_queue.at(m_queued) = intent;
  ++m_queued;
  return {};
}

/// @details
/// The order is the contract in control-loop.md. Step 2 runs before the supervisor so
/// lost feedback stops the outputs in the same tick. The settled flags the supervisor,
/// manual control, and focus control read are the previous tick's shaper outputs, the
/// latest there are when they decide. Steps 7 and 8 are one call: `Axis::actuate` both
/// runs the controller and writes the pulse (or `stop()`).
std::span<const IntentResult_t> ControlLoop::tick(uint64_t nowUs, const TickInputs_t& inputs)
{
  // 1. Drain intents.
  const std::span<const SupervisorRequest> requests{drainIntents(nowUs)};

  // 2. Read inputs.
  const ImuSnapshot_t imu{m_imu.step(nowUs, m_imuSensor.read())};
  std::array<bool, AXIS_COUNT> feedbackOk{};
  for (std::size_t a{}; a < AXIS_COUNT; ++a)
  {
    m_measured.at(a) = m_axes.at(a).measure(nowUs);
    feedbackOk.at(a) = m_measured.at(a).feedbackOk;
  }
  std::array<LimitSwitches_t, AXIS_COUNT> limits;
  limits.at(EL) = {.low = m_elLow.active(), .high = m_elHigh.active()};
  limits.at(FOCUS) = {.low = m_focusLow.active(), .high = m_focusHigh.active()};

  // 3. Supervisor step. `m_snapshot.shaped` still holds the previous tick's outputs.
  const std::array<ShaperOutput_t, AXIS_COUNT>& previousShaped{m_snapshot.shaped};
  const SupervisorInputs supervisorInputs{
      .feedbackOk = feedbackOk,
      .limits = limits,
      .tubeElevationDeg = imu.tubeElevationDeg,
      .imuPlausible = imu.plausible,
      .link = inputs.link,
      .trajectoryBufferEmpty = m_executor.empty(),
      .trajectoryEndReached = m_executor.endReached(nowUs),
      .trajectoryLastPointUs = m_executor.lastPointUs(),
      .focusTargetActive = m_focus.snapshot().has_value(),
      .azSettled = previousShaped.at(AZ).settled,
      .elSettled = previousShaped.at(EL).settled,
      .updateActive = inputs.updateActive,
      .requests = requests,
  };
  const SupervisorOutputs_t out{m_supervisor.step(nowUs, supervisorInputs)};

  // 4. Apply decisions.
  applyDecisions(nowUs, out);

  // 5. Select setpoint sources.
  const std::optional<AzEl_t> azEl{azElTarget(nowUs, out)};
  std::array<std::optional<double>, AXIS_COUNT> targets{};
  if (azEl)
  {
    targets.at(AZ) = azEl->azDeg;
    targets.at(EL) = azEl->elDeg;
  }
  if (isOperating(out.mode))
  {
    targets.at(FOCUS) = m_focus.target(previousShaped.at(FOCUS).settled, out.permits.at(FOCUS),
                                       m_measured.at(FOCUS).angleDeg);
  }

  // 6. Shape; 7 and 8. Actuate and write outputs.
  for (std::size_t a{}; a < AXIS_COUNT; ++a)
  {
    const Permit_t& permit{out.permits.at(a)};
    m_snapshot.shaped.at(a) =
        m_shapers.at(a).shape(nowUs, targets.at(a), permit, m_measured.at(a).angleDeg);
    AxisSnapshot_t axis{m_axes.at(a).actuate(nowUs, m_snapshot.shaped.at(a).setpoint, permit)};
    axis.limitLow = limits.at(a).low;
    axis.limitHigh = limits.at(a).high;
    m_snapshot.axes.at(a) = axis;
  }

  // 9. Publish snapshots.
  m_snapshot.nowUs = nowUs;
  m_snapshot.supervisor = out;
  m_snapshot.trajectory = m_executor.snapshot(nowUs);
  m_snapshot.imu = imu;
  m_snapshot.manual = m_manual.snapshot();
  m_snapshot.focusTargetDeg = m_focus.snapshot();

  const std::size_t resultCount{m_queued};
  m_queued = 0;
  return std::span{m_results}.first(resultCount);
}

void ControlLoop::noteOverrun()
{
  ++m_snapshot.overruns;
}

const ControlSnapshot_t& ControlLoop::snapshot() const
{
  return m_snapshot;
}

/// @details
/// `TrajectoryAppend` and `ApplyConfig` are answered here, before the supervisor step, so an
/// append and a `StartTrajectory` in the same burst see a non-empty buffer, and a new config
/// governs this whole tick. A `BeginUpdate` without an update gate is refused here too, so the
/// supervisor never enters Updating with nothing to run the update.
std::span<const SupervisorRequest> ControlLoop::drainIntents(uint64_t nowUs)
{
  m_requestCount = 0;
  for (std::size_t i{}; i < m_queued; ++i)
  {
    const Intent_t& intent{m_queue.at(i)};
    m_results.at(i) = {.tag = intent.tag, .result = {}, .nowUs = nowUs};
    if (const auto* append{std::get_if<TrajectoryAppendIntent_t>(&intent.body)})
    {
      m_results.at(i).result =
          m_executor.append(nowUs, append->id, std::span{append->points}.first(append->count));
    }
    else if (const auto* apply{std::get_if<ApplyConfigIntent_t>(&intent.body)})
    {
      applyConfig(apply->config);
    }
    else if (m_ota == nullptr && std::holds_alternative<BeginUpdateIntent_t>(intent.body))
    {
      m_results.at(i).result = std::unexpected{RejectReason::OTA_FAILED};
    }
    else if (const std::optional<SupervisorRequest> request{requestFor(intent.body)})
    {
      m_requests.at(m_requestCount) = *request;
      m_requestIntent.at(m_requestCount) = i;
      ++m_requestCount;
    }
  }
  return std::span{m_requests}.first(m_requestCount);
}

/// @details
/// Each component keeps its state (filters, integrators, the shaped setpoint), so the mode
/// and position carry through; values each component documents as constructor-only (the
/// axis's angle reference) stay until the next boot.
void ControlLoop::applyConfig(const ControlLoopConfig_t& config)
{
  m_supervisor.apply(config.supervisor);
  m_imu.apply(config.imu);
  for (std::size_t a{}; a < AXIS_COUNT; ++a)
  {
    m_axes.at(a).apply(config.axes.at(a));
    m_shapers.at(a).apply(config.shapers.at(a));
  }
}

/// @details
/// Second owners are called in queue order, only for accepted requests: `ManualMove` →
/// manual `set`, `StopManual` → manual `clear`, `Focus` → focus `set` (a jog against this
/// tick's measured focus angle), `BeginUpdate` → the update gate's `start`, whose refusal
/// replaces the supervisor's acceptance (no update is then in progress, so the next tick leaves
/// Updating). Manual control is also cleared whenever the mode is not
/// Manual, so a manual move never survives leaving Manual. Then the clear flags.
void ControlLoop::applyDecisions(uint64_t nowUs, const SupervisorOutputs_t& out)
{
  for (std::size_t k{}; k < m_requestCount; ++k)
  {
    const std::size_t i{m_requestIntent.at(k)};
    const RequestResult& result{out.results.at(k)};
    m_results.at(i).result = result;
    if (!result)
    {
      continue;
    }
    const IntentBody& body{m_queue.at(i).body};
    if (const auto* move{std::get_if<ManualMoveIntent_t>(&body)})
    {
      m_manual.set(move->target);
    }
    else if (std::holds_alternative<StopManualIntent_t>(body))
    {
      m_manual.clear();
    }
    else if (const auto* focus{std::get_if<FocusIntent_t>(&body)})
    {
      m_focus.set(focus->move, m_measured.at(FOCUS).angleDeg);
    }
    else if (const auto* update{std::get_if<BeginUpdateIntent_t>(&body)})
    {
      // `drainIntents` refused the request without a gate, so one exists here.
      m_results.at(i).result = m_ota->start(nowUs, update->sizeBytes, update->sha256);
    }
  }
  if (out.mode != Mode::MANUAL)
  {
    m_manual.clear();
  }
  if (out.clearTrajectory)
  {
    m_executor.clear();
  }
  if (out.clearFocus)
  {
    m_focus.clear();
  }
}

std::optional<AzEl_t> ControlLoop::azElTarget(uint64_t nowUs, const SupervisorOutputs_t& out)
{
  switch (out.mode)
  {
  case Mode::TRAJECTORY:
    return m_executor.setpoint(nowUs);
  case Mode::MANUAL:
  {
    const std::array<ShaperOutput_t, AXIS_COUNT>& previous{m_snapshot.shaped};
    const AzEl_t position{
        .azDeg = positionOf(previous.at(AZ), m_measured.at(AZ).angleDeg),
        .elDeg = positionOf(previous.at(EL), m_measured.at(EL).angleDeg),
    };
    return m_manual.target(nowUs, position, previous.at(AZ).settled && previous.at(EL).settled,
                           out.permits.at(EL));
  }
  case Mode::HOLD:
  case Mode::FAULT:
  case Mode::UPDATING:
    return std::nullopt;
  }
  return std::nullopt;
}

} // namespace core
