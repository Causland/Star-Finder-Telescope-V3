/// @file
/// Manual rate and go-to targets.

#include "core/setpoint/manual_control.hpp"

#include "core/az_el.hpp"
#include "core/time.hpp"

#include <cstdint>
#include <optional>
#include <variant>

namespace core
{

void ManualControl::set(const ManualTarget& target)
{
  m_target = target;
  m_lastUs.reset();
}

void ManualControl::clear()
{
  m_target.reset();
  m_lastUs.reset();
}

/// @details
/// Rate: the target is the current position plus one tick's travel at the rate. The
/// shaper then sees a target moving at the rate and accelerates to it within its caps;
/// a blocked direction holds the shaped position, and the target stays one tick ahead.
/// The first call after `set` has no time step, so the target is the position.
///
/// Go-to: the settled flags come from the previous tick, so on the first call after
/// `set` they describe the previous target and are ignored. From the second call they
/// describe this go-to.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): time, position, and flag differ in type.
std::optional<AzEl_t> ManualControl::target(uint64_t nowUs, const AzEl_t& positionDeg, bool settled)
{
  if (!m_target)
  {
    return std::nullopt;
  }
  const bool first{!m_lastUs};
  const double dtSec{first ? 0.0 : usToSec(nowUs - *m_lastUs)};
  m_lastUs = nowUs;

  if (const auto* rate{std::get_if<AzElRate_t>(&*m_target)})
  {
    return AzEl_t{.azDeg = positionDeg.azDeg + (rate->azDps * dtSec),
                  .elDeg = positionDeg.elDeg + (rate->elDps * dtSec)};
  }
  if (!first && settled)
  {
    clear();
    return std::nullopt;
  }
  return std::get<AzEl_t>(*m_target);
}

const std::optional<ManualTarget>& ManualControl::snapshot() const
{
  return m_target;
}

} // namespace core
