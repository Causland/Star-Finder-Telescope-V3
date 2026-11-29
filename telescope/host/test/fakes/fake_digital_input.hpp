/// @file
/// Shared test fake for core::DigitalInput.

#pragma once

#include "core/hw/digital_input.hpp"

namespace test
{

/// Reports whatever state the test set, on every call.
///
/// The control loop reads each switch once per tick, so a test sets the state before
/// each step: toggling it every tick is a bouncing switch, leaving it set is a stuck one.
class FakeDigitalInput final : public core::DigitalInput
{
public:
  /// Get the state the test set.
  ///
  /// @return the last value passed to `setActive`, or false if none.
  [[nodiscard]] bool active() override { return m_active; }

  /// Set the value `active()` returns from now on.
  ///
  /// @param[in] active true for a pressed switch.
  void setActive(bool active) { m_active = active; }

private:
  bool m_active{}; ///< Value returned by `active()`.
};

} // namespace test
