/// @file
/// The simulated mount.

#include "sim/mount.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace sim
{

namespace
{

/// One shaft turn, in degrees.
constexpr double TURN_DEG{360.0};

/// µs per second.
constexpr double US_PER_SEC{1e6};

/// Longest integration step, in µs. Within a step the motion is solved exactly; the steps only
/// bound how late a hard stop is noticed.
constexpr uint64_t MAX_STEP_US{1'000};

/// A coasting shaft slower than this has stopped, in °/s.
constexpr double STOPPED_DPS{1e-6};

/// Random stream of an axis's speed noise; the axis index is added.
constexpr uint64_t NOISE_STREAM{0};

/// Random stream of an axis's feedback jitter; the axis index is added.
constexpr uint64_t JITTER_STREAM{core::AXIS_COUNT};

/// The SplitMix64 finalizer: a well-mixed 64-bit value from any 64-bit value.
///
/// @param[in] value the input.
///
/// @return the mixed value.
constexpr uint64_t splitMix(uint64_t value)
{
  value += 0x9E3779B97F4A7C15ULL;
  value = (value ^ (value >> 30U)) * 0xBF58476D1CE4E5B9ULL;
  value = (value ^ (value >> 27U)) * 0x94D049BB133111EBULL;
  return value ^ (value >> 31U);
}

/// A random value that depends only on its arguments, so a run repeats exactly whatever order
/// the mount is called in.
///
/// @param[in] seed the run's seed.
/// @param[in] stream which quantity it is for.
/// @param[in] index which value of that quantity (a noise interval, a feedback period).
///
/// @return the random value.
constexpr uint64_t randomAt(uint64_t seed, uint64_t stream, uint64_t index)
{
  return splitMix(splitMix(splitMix(seed) ^ stream) ^ index);
}

/// @param[in] random a random value.
/// @return it as a uniform number in [-1, 1).
double uniformSigned(uint64_t random)
{
  constexpr double UNIT{0x1p-53};
  return (2.0 * static_cast<double>(random >> 11U) * UNIT) - 1.0;
}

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

/// @param[in] params the axis.
/// @param[in] gearStartDeg where the gears are at startup, in degrees of the axis.
/// @param[in] gearDeg where the gears are, in degrees of the axis.
/// @return the shaft angle there, multi-turn, in degrees.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): two gear angles, named so.
double shaftDegAt(const AxisParams_t& params, double gearStartDeg, double gearDeg)
{
  const double sign{params.reversed ? -1.0 : 1.0};
  return params.startShaftDeg + (sign * (gearDeg - gearStartDeg) * params.gearRatio);
}

/// @param[in] params the axis.
/// @return how far a load holds the axis from where the gears are, in degrees; 0 for no load.
double loadOffsetDeg(const AxisParams_t& params)
{
  return static_cast<double>(std::to_underlying(params.gearLoad)) * params.backlashDeg / 2.0;
}

/// @param[in] value a time, in µs.
/// @param[in] intervalUs an interval, in µs; more than 0.
/// @return the first multiple of the interval after the time.
uint64_t nextMultiple(uint64_t value, uint64_t intervalUs)
{
  return ((value / intervalUs) + 1) * intervalUs;
}

/// @param[in] end an end of travel.
/// @return its index in per-end arrays.
std::size_t endIndex(LimitEnd end)
{
  return static_cast<std::size_t>(std::to_underlying(end));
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

/// @details The stops are turned into shaft limits once: a stop holds the axis, so the shaft
/// can turn on past it by half the gear play. A start outside the stops is moved to the nearest
/// stop.
Mount::Mount(const MountParams_t& params) : m_params{params}
{
  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    AxisParams_t& axisParams{m_params.axes.at(axis)};
    if (axisParams.low.stopDeg)
    {
      axisParams.startDeg = std::max(axisParams.startDeg, *axisParams.low.stopDeg);
    }
    if (axisParams.high.stopDeg)
    {
      axisParams.startDeg = std::min(axisParams.startDeg, *axisParams.high.stopDeg);
    }

    AxisState_t& state{m_axes.at(axis)};
    state.shaftDeg = axisParams.startShaftDeg;
    state.axisDeg = axisParams.startDeg;
    state.gearStartDeg = axisParams.startDeg - loadOffsetDeg(axisParams);
    const double halfPlayDeg{axisParams.backlashDeg / 2.0};
    std::optional<double> lowShaftDeg;
    std::optional<double> highShaftDeg;
    if (axisParams.low.stopDeg)
    {
      lowShaftDeg =
          shaftDegAt(axisParams, state.gearStartDeg, *axisParams.low.stopDeg - halfPlayDeg);
    }
    if (axisParams.high.stopDeg)
    {
      highShaftDeg =
          shaftDegAt(axisParams, state.gearStartDeg, *axisParams.high.stopDeg + halfPlayDeg);
    }
    if (axisParams.reversed)
    {
      std::swap(lowShaftDeg, highShaftDeg);
    }
    state.minShaftDeg = lowShaftDeg;
    state.maxShaftDeg = highShaftDeg;
  }
}

void Mount::setPulseUs(uint64_t nowUs, core::AxisId axis, uint32_t widthUs)
{
  const std::scoped_lock lock{m_mutex};
  (void)advanceLocked(nowUs);
  m_axes.at(core::index(axis)).pulseUs = widthUs;
}

void Mount::stopPulses(uint64_t nowUs, core::AxisId axis)
{
  const std::scoped_lock lock{m_mutex};
  (void)advanceLocked(nowUs);
  m_axes.at(core::index(axis)).pulseUs.reset();
}

std::optional<core::PulseSample_t> Mount::feedback(uint64_t nowUs, core::AxisId axis)
{
  const std::scoped_lock lock{m_mutex};
  const uint64_t atUs{advanceLocked(nowUs)};
  const AxisState_t& state{m_axes.at(core::index(axis))};
  if (state.feedbackLost)
  {
    return state.frozenFeedback;
  }
  return liveFeedbackLocked(core::index(axis), atUs);
}

bool Mount::limitSwitch(uint64_t nowUs, core::AxisId axis, LimitEnd end)
{
  const std::scoped_lock lock{m_mutex};
  (void)advanceLocked(nowUs);
  return switchLocked(core::index(axis), end);
}

void Mount::setFeedbackLost(uint64_t nowUs, core::AxisId axis, bool lost)
{
  const std::scoped_lock lock{m_mutex};
  const uint64_t atUs{advanceLocked(nowUs)};
  AxisState_t& state{m_axes.at(core::index(axis))};
  if (lost && !state.feedbackLost)
  {
    state.frozenFeedback = liveFeedbackLocked(core::index(axis), atUs);
  }
  else if (!lost)
  {
    state.frozenFeedback.reset();
  }
  state.feedbackLost = lost;
}

void Mount::setSwitchStuck(core::AxisId axis, LimitEnd end, std::optional<bool> stuckValue)
{
  const std::scoped_lock lock{m_mutex};
  m_axes.at(core::index(axis)).switchStuck.at(endIndex(end)) = stuckValue;
}

MountTruth_t Mount::truth(uint64_t nowUs)
{
  const std::scoped_lock lock{m_mutex};
  MountTruth_t truth{.atUs = advanceLocked(nowUs)};
  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    truth.axes.at(axis) = truthLocked(axis);
  }
  return truth;
}

/// @details Each axis is integrated in steps that end at every multiple of `MAX_STEP_US` and
/// of the noise interval, so the commanded speed is constant within a step and the steps fall
/// at the same times however often the mount is called. An axis at rest with no command and no
/// sag is skipped.
uint64_t Mount::advanceLocked(uint64_t nowUs)
{
  const uint64_t atUs{std::max(nowUs, m_lastUs)};
  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    const AxisState_t& state{m_axes.at(axis)};
    const ServoParams_t& servo{m_params.axes.at(axis).servo};
    if (state.shaftSpeedDps == 0.0 && commandedSpeedDps(servo, state.pulseUs) == 0.0 &&
        sagSpeedDpsLocked(axis) == 0.0)
    {
      continue;
    }
    uint64_t fromUs{m_lastUs};
    while (fromUs < atUs)
    {
      uint64_t toUs{std::min(atUs, nextMultiple(fromUs, MAX_STEP_US))};
      if (servo.speedNoiseIntervalUs > 0)
      {
        toUs = std::min(toUs, nextMultiple(fromUs, servo.speedNoiseIntervalUs));
      }
      stepAxisLocked(axis, fromUs, toUs);
      moveAxisLocked(axis);
      fromUs = toUs;
    }
  }
  m_lastUs = atUs;
  return atUs;
}

/// @details A first-order lag toward the commanded speed (plus this interval's noise), solved
/// exactly: v(t) = vc + (v0 − vc)·e^(−t/τ), x(t) = x0 + vc·t + (v0 − vc)·τ·(1 − e^(−t/τ)). A
/// shaft at a stop and driven into it stalls there; one that reaches a stop stops dead. A load
/// that turns the servo takes the place of the commanded speed, without the noise.
void Mount::stepAxisLocked(std::size_t axis, uint64_t fromUs, uint64_t toUs)
{
  const ServoParams_t& servo{m_params.axes.at(axis).servo};
  AxisState_t& state{m_axes.at(axis)};

  double targetDps{commandedSpeedDps(servo, state.pulseUs)};
  if (targetDps == 0.0)
  {
    targetDps = sagSpeedDpsLocked(axis);
  }
  else if (servo.speedNoiseDps > 0.0 && servo.speedNoiseIntervalUs > 0)
  {
    const uint64_t random{
        randomAt(m_params.seed, NOISE_STREAM + axis, fromUs / servo.speedNoiseIntervalUs)};
    targetDps += servo.speedNoiseDps * uniformSigned(random);
  }

  if ((state.maxShaftDeg && state.shaftDeg >= *state.maxShaftDeg && targetDps >= 0.0) ||
      (state.minShaftDeg && state.shaftDeg <= *state.minShaftDeg && targetDps <= 0.0))
  {
    state.shaftSpeedDps = 0.0;
    return;
  }

  const double dtSec{static_cast<double>(toUs - fromUs) / US_PER_SEC};
  if (servo.lagTimeConstantUs == 0)
  {
    state.shaftDeg += targetDps * dtSec;
    state.shaftSpeedDps = targetDps;
  }
  else
  {
    const double tauSec{static_cast<double>(servo.lagTimeConstantUs) / US_PER_SEC};
    const double decay{std::exp(-dtSec / tauSec)};
    const double excessDps{state.shaftSpeedDps - targetDps};
    state.shaftDeg += (targetDps * dtSec) + (excessDps * tauSec * (1.0 - decay));
    state.shaftSpeedDps = targetDps + (excessDps * decay);
    // A coasting shaft never quite reaches 0; call it stopped once the speed is negligible, so
    // an idle axis needs no more steps.
    if (targetDps == 0.0 && std::abs(state.shaftSpeedDps) < STOPPED_DPS)
    {
      state.shaftSpeedDps = 0.0;
    }
  }

  if (state.maxShaftDeg && state.shaftDeg > *state.maxShaftDeg)
  {
    state.shaftDeg = *state.maxShaftDeg;
    state.shaftSpeedDps = 0.0;
  }
  else if (state.minShaftDeg && state.shaftDeg < *state.minShaftDeg)
  {
    state.shaftDeg = *state.minShaftDeg;
    state.shaftSpeedDps = 0.0;
  }
}

/// @details The feedback signal runs from startup at its fixed period. The latest complete
/// period ended at the last multiple of the period; its duty cycle is the shaft's now, since a
/// period is about 1 ms. The jitter is drawn per period, so every read of one period agrees.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): an axis index and a time, named so.
std::optional<core::PulseSample_t> Mount::liveFeedbackLocked(std::size_t axis, uint64_t atUs) const
{
  const ServoParams_t& servo{m_params.axes.at(axis).servo};
  const uint64_t periodUs{servo.feedbackPeriodUs};
  if (periodUs < 2 || atUs < periodUs)
  {
    return std::nullopt;
  }
  const uint64_t periodIndex{atUs / periodUs};
  auto highUs{static_cast<int64_t>(
      std::lround(dutyAt(servo, m_axes.at(axis).shaftDeg) * static_cast<double>(periodUs)))};
  if (servo.feedbackJitterUs > 0)
  {
    const uint64_t span{(2 * static_cast<uint64_t>(servo.feedbackJitterUs)) + 1};
    const uint64_t random{randomAt(m_params.seed, JITTER_STREAM + axis, periodIndex)};
    highUs += static_cast<int64_t>(random % span) - static_cast<int64_t>(servo.feedbackJitterUs);
  }
  highUs = std::clamp<int64_t>(highUs, 1, static_cast<int64_t>(periodUs) - 1);
  return core::PulseSample_t{.highUs = static_cast<uint32_t>(highUs),
                             .periodUs = servo.feedbackPeriodUs,
                             .atUs = periodIndex * periodUs};
}

bool Mount::switchLocked(std::size_t axis, LimitEnd end) const
{
  if (const std::optional<bool>& stuck{m_axes.at(axis).switchStuck.at(endIndex(end))}; stuck)
  {
    return *stuck;
  }
  const AxisParams_t& params{m_params.axes.at(axis)};
  const double axisDeg{m_axes.at(axis).axisDeg};
  if (end == LimitEnd::LOW)
  {
    return params.low.switchDeg && axisDeg <= *params.low.switchDeg;
  }
  return params.high.switchDeg && axisDeg >= *params.high.switchDeg;
}

/// @details The stop on the load's side carries the load once the axis is on it, so the shaft
/// does not run on through the gear play.
double Mount::sagSpeedDpsLocked(std::size_t axis) const
{
  const AxisParams_t& params{m_params.axes.at(axis)};
  const AxisState_t& state{m_axes.at(axis)};
  const bool held{state.pulseUs &&
                  (params.centerHolds || commandedSpeedDps(params.servo, state.pulseUs) != 0.0)};
  const bool onStop{(params.gearLoad == GearLoad::LOW && params.low.stopDeg &&
                     state.axisDeg <= *params.low.stopDeg) ||
                    (params.gearLoad == GearLoad::HIGH && params.high.stopDeg &&
                     state.axisDeg >= *params.high.stopDeg)};
  if (held || onStop)
  {
    return 0.0;
  }
  const double sign{params.reversed ? -1.0 : 1.0};
  return sign * static_cast<double>(std::to_underlying(params.gearLoad)) * params.sagDps *
         params.gearRatio;
}

/// @details With a load the axis rests against one side of the play. Without, it stays where it
/// is until a side of the play reaches it and pushes it along.
void Mount::moveAxisLocked(std::size_t axis)
{
  const AxisParams_t& params{m_params.axes.at(axis)};
  AxisState_t& state{m_axes.at(axis)};
  const double sign{params.reversed ? -1.0 : 1.0};
  const double gearDeg{state.gearStartDeg +
                       (sign * (state.shaftDeg - params.startShaftDeg) / params.gearRatio)};
  if (params.gearLoad == GearLoad::NONE)
  {
    const double halfPlayDeg{params.backlashDeg / 2.0};
    state.axisDeg = std::clamp(state.axisDeg, gearDeg - halfPlayDeg, gearDeg + halfPlayDeg);
  }
  else
  {
    state.axisDeg = gearDeg + loadOffsetDeg(params);
  }
  if (params.low.stopDeg)
  {
    state.axisDeg = std::max(state.axisDeg, *params.low.stopDeg);
  }
  if (params.high.stopDeg)
  {
    state.axisDeg = std::min(state.axisDeg, *params.high.stopDeg);
  }
}

AxisTruth_t Mount::truthLocked(std::size_t axis) const
{
  const AxisParams_t& params{m_params.axes.at(axis)};
  const AxisState_t& state{m_axes.at(axis)};
  const bool atMinShaft{state.minShaftDeg && state.shaftDeg <= *state.minShaftDeg};
  const bool atMaxShaft{state.maxShaftDeg && state.shaftDeg >= *state.maxShaftDeg};
  const bool onLowStop{params.low.stopDeg && state.axisDeg <= *params.low.stopDeg};
  const bool onHighStop{params.high.stopDeg && state.axisDeg >= *params.high.stopDeg};
  return {.axisDeg = state.axisDeg,
          .shaftDeg = state.shaftDeg,
          .shaftSpeedDps = state.shaftSpeedDps,
          .pulseUs = state.pulseUs,
          .commandedSpeedDps = commandedSpeedDps(params.servo, state.pulseUs),
          .lowSwitch = switchLocked(axis, LimitEnd::LOW),
          .highSwitch = switchLocked(axis, LimitEnd::HIGH),
          .lowSwitchStuck = state.switchStuck.at(endIndex(LimitEnd::LOW)),
          .highSwitchStuck = state.switchStuck.at(endIndex(LimitEnd::HIGH)),
          .atLowStop = onLowStop || (params.reversed ? atMaxShaft : atMinShaft),
          .atHighStop = onHighStop || (params.reversed ? atMinShaft : atMaxShaft),
          .feedbackLost = state.feedbackLost};
}

} // namespace sim
