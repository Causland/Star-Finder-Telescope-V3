/// @file
/// Hardware interface for one limit switch.

#pragma once

namespace core
{

/// Current state of one limit switch. Four instances: focus low/high, elevation low/high.
///
/// Implementations are drivers only: they report the pin as read, with the wiring's
/// polarity already applied. Debouncing and judging a stuck switch belong to the
/// supervisor.
class DigitalInput
{
public:
  DigitalInput() = default;
  DigitalInput(const DigitalInput&) = delete;
  DigitalInput& operator=(const DigitalInput&) = delete;
  DigitalInput(DigitalInput&&) = delete;
  DigitalInput& operator=(DigitalInput&&) = delete;

  /// Read the switch now.
  ///
  /// @return true if the switch is pressed.
  [[nodiscard]] virtual bool active() = 0;

protected:
  ~DigitalInput() = default;
};

} // namespace core
