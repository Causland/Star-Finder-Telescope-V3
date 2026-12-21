/// @file
/// The simulated mount.

#include "sim/mount.hpp"

#include <algorithm>
#include <cmath>

namespace sim
{

namespace
{

/// One shaft turn, in degrees.
constexpr double TURN_DEG{360.0};

/// µs per second.
constexpr double US_PER_SEC{1e6};

/// @param[in] servo the servo.
/// @param[in] shaftDeg the shaft angle, multi-turn, in degrees.
/// @return the feedback duty cycle at that angle.
double dutyAt(const ServoParams_t& servo, double shaftDeg)
{
  double withinTurnDeg{std::fmod(shaftDeg, TURN_DEG)};
  if (withinTurnDeg < 0.0)
  {
    withinTurnDeg += TURN_DEG;
  }
  // The duty cycle falls as the reported angle rises (see core::ShaftUnwrapper::shaftDeg).
  return servo.dutyMax - ((withinTurnDeg / TURN_DEG) * (servo.dutyMax - servo.dutyMin));
}

} // namespace

double commandedSpeedDps(const ServoParams_t& servo, std::optional<uint32_t> pulseUs)
{
  if (!pulseUs)
  {
    return 0.0;
  }
  const double offsetUs{static_cast<double>(*pulseUs) - static_cast<double>(servo.centerUs)};
  if (std::abs(offsetUs) <= servo.deadbandUs)
  {
    return 0.0;
  }
  const double fraction{std::clamp(offsetUs / servo.fullSpeedOffsetUs, -1.0, 1.0)};
  return fraction * servo.maxSpeedDps;
}

Mount::Mount(const Clock& clock, const MountParams_t& params) : m_clock{clock}, m_params{params}
{
  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    m_axes.at(axis).shaftDeg = m_params.axes.at(axis).startShaftDeg;
  }
}

void Mount::setPulseUs(core::AxisId axis, uint32_t widthUs)
{
  const std::scoped_lock lock{m_mutex};
  (void)advanceLocked();
  m_axes.at(core::index(axis)).pulseUs = widthUs;
}

void Mount::stopPulses(core::AxisId axis)
{
  const std::scoped_lock lock{m_mutex};
  (void)advanceLocked();
  m_axes.at(core::index(axis)).pulseUs.reset();
}

/// @details The feedback signal runs from startup at its fixed period. The latest complete
/// period ended at the last multiple of the period; its duty cycle is the shaft's now, since a
/// period is about 1 ms.
std::optional<core::PulseSample_t> Mount::feedback(core::AxisId axis)
{
  const std::scoped_lock lock{m_mutex};
  const uint64_t nowUs{advanceLocked()};
  const ServoParams_t& servo{m_params.axes.at(core::index(axis)).servo};
  const uint64_t periodUs{servo.feedbackPeriodUs};
  if (nowUs < periodUs)
  {
    return std::nullopt;
  }
  const double duty{dutyAt(servo, m_axes.at(core::index(axis)).shaftDeg)};
  return core::PulseSample_t{
      .highUs = static_cast<uint32_t>(std::lround(duty * static_cast<double>(periodUs))),
      .periodUs = servo.feedbackPeriodUs,
      .atUs = (nowUs / periodUs) * periodUs};
}

MountTruth_t Mount::truth()
{
  const std::scoped_lock lock{m_mutex};
  MountTruth_t truth{.atUs = advanceLocked()};
  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    truth.axes.at(axis) = truthLocked(axis);
  }
  return truth;
}

/// @details An ideal servo: it reaches the commanded speed at once.
uint64_t Mount::advanceLocked()
{
  const uint64_t nowUs{std::max(m_clock.nowUs(), m_lastUs)};
  const double dtSec{static_cast<double>(nowUs - m_lastUs) / US_PER_SEC};
  m_lastUs = nowUs;
  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    AxisState_t& state{m_axes.at(axis)};
    state.shaftSpeedDps = commandedSpeedDps(m_params.axes.at(axis).servo, state.pulseUs);
    state.shaftDeg += state.shaftSpeedDps * dtSec;
  }
  return nowUs;
}

AxisTruth_t Mount::truthLocked(std::size_t axis) const
{
  const AxisParams_t& params{m_params.axes.at(axis)};
  const AxisState_t& state{m_axes.at(axis)};
  const double sign{params.reversed ? -1.0 : 1.0};
  return {.axisDeg =
              params.startDeg + (sign * (state.shaftDeg - params.startShaftDeg) / params.gearRatio),
          .shaftDeg = state.shaftDeg,
          .shaftSpeedDps = state.shaftSpeedDps,
          .pulseUs = state.pulseUs};
}

} // namespace sim
