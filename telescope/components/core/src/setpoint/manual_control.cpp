/// @file
/// Manual rate and go-to targets.

#include "core/setpoint/manual_control.hpp"

#include "core/az_el.hpp"
#include "core/permit.hpp"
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
  m_elBlockedSinceUs.reset();
}

void ManualControl::clear()
{
  m_target.reset();
  m_lastUs.reset();
  m_elBlockedSinceUs.reset();
}

/// @details
/// Rate: the target is the current position plus one tick's travel at the rate, so the
/// shaper sees a target moving at the rate. The first call after `set` has no time step,
/// so the target is the position.
///
/// Go-to: the settled flags come from the previous tick, so on the first call after
/// `set` they describe the previous target and are ignored. From the second call they
/// describe this go-to. A blocked elevation never settles on its angle; once it takes its
/// own position as the target, it does.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): time, position, and flag differ in type.
std::optional<AzEl_t> ManualControl::target(uint64_t nowUs, const AzEl_t& positionDeg, bool settled,
                                            const Permit_t& elPermit)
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

  AzEl_t& goTo{std::get<AzEl_t>(*m_target)};
  if (!blocks(elPermit, goTo.elDeg - positionDeg.elDeg))
  {
    m_elBlockedSinceUs.reset();
  }
  else if (!m_elBlockedSinceUs)
  {
    m_elBlockedSinceUs = nowUs;
  }
  else if (nowUs - *m_elBlockedSinceUs >= GO_TO_BLOCKED_TIMEOUT_US)
  {
    goTo.elDeg = positionDeg.elDeg;
  }
  return goTo;
}

const std::optional<ManualTarget>& ManualControl::snapshot() const
{
  return m_target;
}

} // namespace core
