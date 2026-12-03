/// @file
/// The control runner: feeds queued intents to the control loop and runs its tick.

#pragma once

#include "core/control/control_loop.hpp"

#include <cstdint>
#include <optional>
#include <span>

namespace runtime
{

/// First tag of local (bench console) intents. Tags below it belong to network requests.
inline constexpr uint32_t LOCAL_TAG_BASE{0x8000'0000};

/// @param[in] tag an intent or result tag.
/// @return true if the tag belongs to a network request, whose result goes to the network task.
[[nodiscard]] constexpr bool isNetworkTag(uint32_t tag)
{
  return tag < LOCAL_TAG_BASE;
}

/// Feeds intents to a control loop and ticks it, holding one intent the loop could not take.
///
/// The loop's intent queue is bounded. An intent refused as `BUSY` is kept and offered first on
/// the next tick, so none is lost or reordered. Not thread-safe; no heap.
class ControlRunner
{
public:
  /// Create a runner with nothing held.
  ///
  /// @param[in] loop the control loop; must outlive the runner and be used only through it.
  explicit ControlRunner(core::ControlLoop& loop);

  /// Submit pending intents, then run one tick.
  ///
  /// Offers the held intent first, then calls `next` until it yields nothing or the loop
  /// answers `BUSY` (that intent is then held).
  ///
  /// @tparam NextIntent callable returning `std::optional<core::Intent_t>`.
  /// @param[in] nowUs the tick's time, in µs.
  /// @param[in] inputs inputs from outside the tick.
  /// @param[in] next yields the next intent, or nothing; not called while one is held and the
  ///   loop is full.
  /// @return the tick's results; valid until the next tick.
  template <typename NextIntent>
  std::span<const core::IntentResult_t> tick(uint64_t nowUs, const core::TickInputs_t& inputs,
                                             NextIntent next)
  {
    while (m_held || (m_held = next()))
    {
      if (!m_loop.submit(*m_held))
      {
        break;
      }
      m_held.reset();
    }
    return m_loop.tick(nowUs, inputs);
  }

private:
  core::ControlLoop& m_loop;            ///< The control loop.
  std::optional<core::Intent_t> m_held; ///< Intent the loop refused as busy, offered next tick.
};

} // namespace runtime
