/// @file
/// Feedback 360 duty cycle to a continuous multi-turn shaft angle.

#include "core/axis/shaft_unwrapper.hpp"

#include "core/time.hpp"

#include <algorithm>

namespace core
{

namespace
{

/// Degrees in one shaft turn.
constexpr double TURN_DEG{360.0};

} // namespace

ShaftUnwrapper::ShaftUnwrapper(const ShaftUnwrapperConfig_t& config) : m_config{config} {}

void ShaftUnwrapper::apply(const ShaftUnwrapperConfig_t& config)
{
  m_config = config;
}

/// @details Order of checks: no sample, stale, invalid, already unwrapped, ambiguous gap.
/// A stale or invalid sample leaves the state untouched, so the gap to the next good
/// sample keeps growing and is judged by the ambiguity rule when feedback returns.
ShaftAngle_t ShaftUnwrapper::update(uint64_t nowUs, std::optional<PulseSample_t> sample)
{
  if (!sample)
  {
    return snapshotWith(false);
  }

  // A sample timed just after `now` was read is fresh, not stale.
  const uint64_t ageUs{nowUs > sample->atUs ? nowUs - sample->atUs : 0};
  if (ageUs > m_config.staleTimeoutUs)
  {
    return snapshotWith(false);
  }

  const std::optional<double> newShaftDeg{shaftDeg(*sample)};
  if (!newShaftDeg)
  {
    return snapshotWith(false);
  }

  if (!m_seeded)
  {
    m_seeded = true;
    m_originDeg = *newShaftDeg;
    m_lastShaftDeg = *newShaftDeg;
    m_lastAtUs = sample->atUs;
    return snapshotWith(true);
  }

  // PulseCapture returns the same sample until a newer period completes.
  if (sample->atUs <= m_lastAtUs)
  {
    return snapshotWith(true);
  }

  const double gapSec{usToSec(sample->atUs - m_lastAtUs)};
  m_lastAtUs = sample->atUs;

  // Two samples within half a turn of travel cannot hide a whole turn between them; any
  // longer gap can, whatever the angle change shows.
  if (gapSec * m_config.maxShaftSpeedDps >= TURN_DEG / 2.0)
  {
    m_lastShaftDeg = *newShaftDeg;
    ++m_epoch;
    return snapshotWith(false);
  }

  const double deltaDeg{*newShaftDeg - m_lastShaftDeg};
  if (deltaDeg > TURN_DEG / 2.0)
  {
    --m_turns;
  }
  else if (deltaDeg < -TURN_DEG / 2.0)
  {
    ++m_turns;
  }
  m_lastShaftDeg = *newShaftDeg;
  return snapshotWith(true);
}

/// @details The Feedback 360's duty cycle falls as the shaft turns the way a pulse above
/// center drives it (Parallax datasheet), so the map is inverted: dutyMax is 0° and
/// dutyMin is 360°. Readings slightly outside the calibrated range happen near the wrap;
/// they clamp to the ends of the turn instead of failing. Only a period outside its range,
/// or a duty cycle of 0 or 1, is invalid.
std::optional<double> ShaftUnwrapper::shaftDeg(const PulseSample_t& sample) const
{
  if (sample.periodUs < m_config.periodMinUs || sample.periodUs > m_config.periodMaxUs ||
      sample.highUs == 0 || sample.highUs >= sample.periodUs)
  {
    return std::nullopt;
  }

  const double duty{static_cast<double>(sample.highUs) / sample.periodUs};
  const double fraction{
      std::clamp((m_config.dutyMax - duty) / (m_config.dutyMax - m_config.dutyMin), 0.0, 1.0)};
  // 360° is the same shaft position as 0°.
  return fraction >= 1.0 ? 0.0 : fraction * TURN_DEG;
}

ShaftAngle_t ShaftUnwrapper::snapshotWith(bool feedbackOk) const
{
  return {.angleDeg = (m_turns * TURN_DEG) + m_lastShaftDeg - m_originDeg,
          .epoch = m_epoch,
          .feedbackOk = feedbackOk};
}

} // namespace core
