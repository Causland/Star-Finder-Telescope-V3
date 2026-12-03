/// @file
/// One control tick: intents, inputs, supervisor, decisions, targets, shaping, axes, snapshots.

#include "core/control/control_loop.hpp"

#include "core/axis/axis.hpp"
#include "core/axis_id.hpp"
#include "core/az_el.hpp"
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
#include <variant>

namespace core
{
namespace
{
constexpr std::size_t AZ{index(AxisId::AZ)};
constexpr std::size_t EL{index(AxisId::EL)};
constexpr std::size_t FOCUS{index(AxisId::FOCUS)};

/// The supervisor request a mode or gated intent needs.
///
/// @return the request; none for the single-owner `TrajectoryAppend`.
std::optional<SupervisorRequest> requestOf(const TrajectoryAppendIntent_t& /*intent*/)
{
  return std::nullopt;
}

/// @copydoc requestOf(const TrajectoryAppendIntent_t&)
std::optional<SupervisorRequest> requestOf(const StartTrajectoryIntent_t& /*intent*/)
{
  return SupervisorRequest::START_TRAJECTORY;
}

/// @copydoc requestOf(const TrajectoryAppendIntent_t&)
std::optional<SupervisorRequest> requestOf(const AbortTrajectoryIntent_t& /*intent*/)
{
  return SupervisorRequest::ABORT_TRAJECTORY;
}

/// @copydoc requestOf(const TrajectoryAppendIntent_t&)
std::optional<SupervisorRequest> requestOf(const ManualMoveIntent_t& /*intent*/)
{
  return SupervisorRequest::ENTER_MANUAL;
}

/// @copydoc requestOf(const TrajectoryAppendIntent_t&)
std::optional<SupervisorRequest> requestOf(const StopManualIntent_t& /*intent*/)
{
  return SupervisorRequest::STOP_MANUAL;
}

/// @copydoc requestOf(const TrajectoryAppendIntent_t&)
std::optional<SupervisorRequest> requestOf(const FocusIntent_t& /*intent*/)
{
  return SupervisorRequest::FOCUS_MOVE;
}

/// @copydoc requestOf(const TrajectoryAppendIntent_t&)
std::optional<SupervisorRequest> requestOf(const ClearFaultIntent_t& /*intent*/)
{
  return SupervisorRequest::CLEAR_FAULT;
}

/// The supervisor request an intent needs, or none for a single-owner intent.
///
/// @param[in] body the intent.
///
/// @return the request, or none.
std::optional<SupervisorRequest> requestFor(const IntentBody& body)
{
  return std::visit([](const auto& intent) { return requestOf(intent); }, body);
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

ControlLoop::ControlLoop(const ControlLoopConfig_t& config, const ControlLoopHardware_t& hardware)
    : m_supervisor{config.supervisor},
      m_shapers{Shaper{config.shapers.at(AZ)}, Shaper{config.shapers.at(EL)},
                Shaper{config.shapers.at(FOCUS)}},
      m_axes{Axis{config.axes.at(AZ), hardware.az.capture, hardware.az.pwm},
             Axis{config.axes.at(EL), hardware.el.capture, hardware.el.pwm},
             Axis{config.axes.at(FOCUS), hardware.focus.capture, hardware.focus.pwm}},
      m_elLow{hardware.elLow}, m_elHigh{hardware.elHigh}, m_focusLow{hardware.focusLow},
      m_focusHigh{hardware.focusHigh}
{
}

bool ControlLoop::submit(const Intent_t& intent)
{
  if (m_queued == INTENT_QUEUE_CAPACITY)
  {
    return false;
  }
  m_queue.at(m_queued) = intent;
  ++m_queued;
  return true;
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
  for (std::size_t a{}; a < AXIS_COUNT; ++a)
  {
    m_measured.at(a) = m_axes.at(a).measure(nowUs);
  }
  std::array<LimitSwitches_t, AXIS_COUNT> limits;
  limits.at(EL) = {.low = m_elLow.active(), .high = m_elHigh.active()};
  limits.at(FOCUS) = {.low = m_focusLow.active(), .high = m_focusHigh.active()};

  // 3. Supervisor step.
  const std::array<ShaperOutput_t, AXIS_COUNT> previousShaped{m_snapshot.shaped};
  SupervisorInputs_t supervisorInputs{
      .feedbackOk = {},
      .limits = limits,
      .tubeElevationDeg = inputs.tubeElevationDeg,
      .imuPlausible = inputs.imuPlausible,
      .link = inputs.link,
      .trajectoryBufferEmpty = m_executor.empty(),
      .trajectoryEndReached = m_executor.endReached(nowUs),
      .trajectoryLastPointUs = m_executor.lastPointUs(),
      .focusTargetActive = m_focus.snapshot().has_value(),
      .azSettled = previousShaped.at(AZ).settled,
      .elSettled = previousShaped.at(EL).settled,
      .otaFailed = inputs.otaFailed,
      .requests = requests,
  };
  for (std::size_t a{}; a < AXIS_COUNT; ++a)
  {
    supervisorInputs.feedbackOk.at(a) = m_measured.at(a).feedbackOk;
  }
  const SupervisorOutputs_t out{m_supervisor.step(nowUs, supervisorInputs)};

  // 4. Apply decisions.
  applyDecisions(out);

  // 5. Select setpoint sources.
  const std::optional<AzEl_t> azEl{azElTarget(nowUs, out.mode)};
  std::array<std::optional<double>, AXIS_COUNT> targets{};
  if (azEl)
  {
    targets.at(AZ) = azEl->azDeg;
    targets.at(EL) = azEl->elDeg;
  }
  targets.at(FOCUS) = focusTarget(out.mode);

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
/// `TrajectoryAppend` is answered here, before the supervisor step, so an append and a
/// `StartTrajectory` in the same burst see a non-empty buffer.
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
/// Second owners are called in queue order, only for accepted requests: `ManualMove` →
/// manual `set`, `StopManual` → manual `clear`, `Focus` → focus `set` (a jog against this
/// tick's measured focus angle). Manual control is also cleared whenever the mode is not
/// Manual, so a manual move never survives leaving Manual. Then the clear flags.
void ControlLoop::applyDecisions(const SupervisorOutputs_t& out)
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

std::optional<AzEl_t> ControlLoop::azElTarget(uint64_t nowUs, Mode mode)
{
  switch (mode)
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
    return m_manual.target(nowUs, position, previous.at(AZ).settled && previous.at(EL).settled);
  }
  case Mode::HOLD:
  case Mode::FAULT:
  case Mode::UPDATING:
    return std::nullopt;
  }
  return std::nullopt;
}

std::optional<double> ControlLoop::focusTarget(Mode mode)
{
  switch (mode)
  {
  case Mode::HOLD:
  case Mode::MANUAL:
  case Mode::TRAJECTORY:
    return m_focus.target(m_snapshot.shaped.at(FOCUS).settled);
  case Mode::FAULT:
  case Mode::UPDATING:
    return std::nullopt;
  }
  return std::nullopt;
}

} // namespace core
