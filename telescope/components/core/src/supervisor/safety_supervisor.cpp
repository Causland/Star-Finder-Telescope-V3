/// @file
/// The safety supervisor's state machine: transitions, gates, fault conditions, permits.

#include "core/supervisor/safety_supervisor.hpp"

#include <cassert>

namespace core
{
namespace
{
/// The refusal for a request not allowed in the current mode.
const std::unexpected<RejectReason> WRONG_MODE{RejectReason::WRONG_MODE};

/// A permit that lets an axis move both ways within its caps.
///
/// @param[in] caps the axis's caps.
///
/// @return the permit.
Permit_t movePermit(const AxisCaps_t& caps)
{
  return {.outputsOff = false,
          .allowPositive = true,
          .allowNegative = true,
          .maxRateDps = caps.maxRateDps,
          .maxAccelDps2 = caps.maxAccelDps2};
}
} // namespace

SafetySupervisor::SafetySupervisor(const SupervisorConfig_t& config) : m_config{config} {}

void SafetySupervisor::apply(const SupervisorConfig_t& config)
{
  m_config = config;
}

/// @details
/// Order within a step:
/// 1. Update the IMU timer and horizon latch, then find the active fault condition. In
///    Hold, Manual, or Trajectory an active condition enters Fault and latches its reason.
///    Updating does not evaluate faults (its outputs are already off).
/// 2. Automatic transitions: link loss, OTA failure, trajectory end.
/// 3. Requests, in queue order, each against the mode left by the one before. A request
///    in the same tick as a new fault is therefore decided in Fault.
/// 4. Permits from the final mode.
SupervisorOutputs_t SafetySupervisor::step(uint64_t nowUs, const SupervisorInputs_t& inputs)
{
  assert(inputs.requests.size() <= MAX_REQUESTS_PER_STEP); // bounded by the intent queue

  SupervisorOutputs_t out{};

  updateImu(nowUs, inputs);
  const std::optional<FaultReason_t> fault{activeFault(nowUs, inputs)};
  const bool canFault{m_mode == Mode::HOLD || m_mode == Mode::MANUAL || m_mode == Mode::TRAJECTORY};
  if (fault && canFault)
  {
    m_faultReason = fault;
    changeMode(Mode::FAULT, out);
  }

  applyAutomaticTransitions(nowUs, inputs, out);

  for (const SupervisorRequest request : inputs.requests)
  {
    out.results.at(out.resultCount) = decide(request, inputs, fault, out);
    ++out.resultCount;
  }

  out.mode = m_mode;
  out.faultReason = m_faultReason;
  out.permits = permits(inputs);
  out.horizonLimited = m_horizonLatched;
  return out;
}

/// @details While the IMU is implausible the horizon rule acts as if the tube is at the
/// limit, so the latch is set and stays set until a plausible reading is above the limit
/// plus the hysteresis band.
void SafetySupervisor::updateImu(uint64_t nowUs, const SupervisorInputs_t& inputs)
{
  if (inputs.imuPlausible)
  {
    m_imuImplausibleSinceUs.reset();
  }
  else if (!m_imuImplausibleSinceUs)
  {
    m_imuImplausibleSinceUs = nowUs;
  }

  if (!inputs.imuPlausible || inputs.tubeElevationDeg <= m_config.horizonLimitDeg)
  {
    m_horizonLatched = true;
  }
  else if (inputs.tubeElevationDeg > m_config.horizonLimitDeg + m_config.horizonHysteresisDeg)
  {
    m_horizonLatched = false;
  }
}

/// @details Order, first match wins: feedback lost (az, el, focus), IMU implausible,
/// limit switch stuck (az, el, focus; az has no switches).
std::optional<FaultReason_t> SafetySupervisor::activeFault(uint64_t nowUs,
                                                           const SupervisorInputs_t& inputs) const
{
  for (std::size_t i{}; i < AXIS_COUNT; ++i)
  {
    if (!inputs.feedbackOk.at(i))
    {
      return FaultReason_t{.kind = FaultKind::FEEDBACK_LOST, .axis = static_cast<AxisId>(i)};
    }
  }

  if (m_imuImplausibleSinceUs &&
      nowUs - *m_imuImplausibleSinceUs > m_config.imuImplausibleTimeoutUs)
  {
    return FaultReason_t{.kind = FaultKind::IMU_IMPLAUSIBLE, .axis = std::nullopt};
  }

  for (std::size_t i{}; i < AXIS_COUNT; ++i)
  {
    if (inputs.limits.at(i).low && inputs.limits.at(i).high)
    {
      return FaultReason_t{.kind = FaultKind::LIMIT_SWITCH_STUCK, .axis = static_cast<AxisId>(i)};
    }
  }

  return std::nullopt;
}

/// @details A trajectory ends once the executor is past its last point and either both
/// az and el have settled or the settle timeout after the last point has passed, so a
/// trajectory always ends even if a point is unreachable. Link loss ends Manual but not
/// Trajectory, which runs to its buffer end.
void SafetySupervisor::applyAutomaticTransitions(uint64_t nowUs, const SupervisorInputs_t& inputs,
                                                 SupervisorOutputs_t& out)
{
  const bool linkLost{inputs.link != LinkState::CONNECTED};

  switch (m_mode)
  {
  case Mode::MANUAL:
    if (linkLost)
    {
      changeMode(Mode::HOLD, out);
    }
    break;
  case Mode::TRAJECTORY:
    if (inputs.trajectoryEndReached &&
        ((inputs.azSettled && inputs.elSettled) ||
         nowUs >= inputs.trajectoryLastPointUs + m_config.settleTimeoutUs))
    {
      changeMode(Mode::HOLD, out);
    }
    break;
  case Mode::UPDATING:
    if (inputs.otaFailed || linkLost)
    {
      changeMode(Mode::HOLD, out);
    }
    break;
  case Mode::HOLD:
  case Mode::FAULT:
    break;
  }
}

/// @details One case per request; each lists the modes from the transition and gate
/// tables in docs/architecture/core/safety-supervisor.md. A request not listed for a mode
/// is refused with `WRONG_MODE`.
RequestResult SafetySupervisor::decide(SupervisorRequest request, const SupervisorInputs_t& inputs,
                                       const std::optional<FaultReason_t>& fault,
                                       SupervisorOutputs_t& out)
{
  switch (request)
  {
  case SupervisorRequest::START_TRAJECTORY:
    if (m_mode != Mode::HOLD && m_mode != Mode::MANUAL)
    {
      return WRONG_MODE;
    }
    if (inputs.trajectoryBufferEmpty)
    {
      return std::unexpected{RejectReason::TRAJECTORY_EMPTY};
    }
    changeMode(Mode::TRAJECTORY, out);
    return {};

  case SupervisorRequest::ABORT_TRAJECTORY:
    if (m_mode != Mode::TRAJECTORY)
    {
      return WRONG_MODE;
    }
    changeMode(Mode::HOLD, out);
    return {};

  case SupervisorRequest::ENTER_MANUAL:
    if (m_mode == Mode::TRAJECTORY)
    {
      return std::unexpected{RejectReason::ABORT_TRAJECTORY_FIRST};
    }
    if (m_mode != Mode::HOLD && m_mode != Mode::MANUAL)
    {
      return WRONG_MODE;
    }
    changeMode(Mode::MANUAL, out);
    return {};

  case SupervisorRequest::STOP_MANUAL:
    if (m_mode != Mode::MANUAL)
    {
      return WRONG_MODE;
    }
    changeMode(Mode::HOLD, out);
    return {};

  case SupervisorRequest::CLEAR_FAULT:
    if (m_mode == Mode::UPDATING)
    {
      return WRONG_MODE;
    }
    if (m_mode != Mode::FAULT)
    {
      return std::unexpected{RejectReason::NOT_IN_FAULT};
    }
    if (fault)
    {
      // Show the cause that blocks clearing now, which may differ from the first one.
      m_faultReason = fault;
      return std::unexpected{RejectReason::FAULT_ACTIVE};
    }
    m_faultReason.reset();
    changeMode(Mode::HOLD, out);
    return {};

  case SupervisorRequest::BEGIN_UPDATE:
    switch (m_mode)
    {
    case Mode::HOLD:
      changeMode(Mode::UPDATING, out);
      return {};
    case Mode::MANUAL:
    case Mode::TRAJECTORY:
      return std::unexpected{RejectReason::STOP_MOTION_FIRST};
    case Mode::FAULT:
      return std::unexpected{RejectReason::CLEAR_FAULT_FIRST};
    case Mode::UPDATING:
      return WRONG_MODE;
    }
    return WRONG_MODE;

  case SupervisorRequest::CONFIG_SAVE:
    switch (m_mode)
    {
    case Mode::HOLD:
    case Mode::FAULT:
      if (inputs.focusTargetActive)
      {
        return std::unexpected{RejectReason::AXES_MOVING};
      }
      return {};
    case Mode::MANUAL:
    case Mode::TRAJECTORY:
      return std::unexpected{RejectReason::AXES_MOVING};
    case Mode::UPDATING:
      return WRONG_MODE;
    }
    return WRONG_MODE;

  case SupervisorRequest::FOCUS_MOVE:
    if (m_mode != Mode::HOLD && m_mode != Mode::MANUAL && m_mode != Mode::TRAJECTORY)
    {
      return WRONG_MODE;
    }
    return {};
  }
  return WRONG_MODE;
}

/// @details Leaving Trajectory, or entering Fault or Updating, clears the trajectory
/// buffer; entering Fault or Updating also clears the focus target, so nothing moves
/// again without a new command.
void SafetySupervisor::changeMode(Mode next, SupervisorOutputs_t& out)
{
  const bool stopsEverything{next == Mode::FAULT || next == Mode::UPDATING};
  if ((m_mode == Mode::TRAJECTORY && next != Mode::TRAJECTORY) || stopsEverything)
  {
    out.clearTrajectory = true;
  }
  if (stopsEverything)
  {
    out.clearFocus = true;
  }
  m_mode = next;
}

/// @details The permit table, then the switch gate and the horizon rule on top. Both only
/// remove directions, so they cannot turn an "outputs off" permit into motion.
std::array<Permit_t, AXIS_COUNT> SafetySupervisor::permits(const SupervisorInputs_t& inputs) const
{
  std::array<Permit_t, AXIS_COUNT> result{};
  Permit_t& az{result.at(index(AxisId::AZ))};
  Permit_t& el{result.at(index(AxisId::EL))};
  Permit_t& focus{result.at(index(AxisId::FOCUS))};

  switch (m_mode)
  {
  case Mode::HOLD:
    focus = movePermit(m_config.caps.at(index(AxisId::FOCUS)));
    break;
  case Mode::MANUAL:
  case Mode::TRAJECTORY:
    az = movePermit(m_config.caps.at(index(AxisId::AZ)));
    el = movePermit(m_config.caps.at(index(AxisId::EL)));
    focus = movePermit(m_config.caps.at(index(AxisId::FOCUS)));
    break;
  case Mode::FAULT:
  case Mode::UPDATING:
    break;
  }

  for (std::size_t i{}; i < AXIS_COUNT; ++i)
  {
    if (inputs.limits.at(i).low)
    {
      result.at(i).allowNegative = false;
    }
    if (inputs.limits.at(i).high)
    {
      result.at(i).allowPositive = false;
    }
  }

  if (m_horizonLatched)
  {
    el.allowNegative = false;
  }

  return result;
}

} // namespace core
