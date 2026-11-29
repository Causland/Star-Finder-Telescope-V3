/// @file
/// Hardware interface for one servo's pulse output.

#pragma once

#include <cstdint>

namespace core
{

/// Sets the servo pulse width. One instance per axis.
///
/// Implementations are drivers only: they emit the width they are given. Range limits,
/// deadband, and the decision to stop belong to the axis.
class PwmOutput
{
public:
  PwmOutput() = default;
  PwmOutput(const PwmOutput&) = delete;
  PwmOutput& operator=(const PwmOutput&) = delete;
  PwmOutput(PwmOutput&&) = delete;
  PwmOutput& operator=(PwmOutput&&) = delete;

  /// Set the pulse width; the latest value wins.
  ///
  /// @param[in] widthUs the pulse width, in µs.
  virtual void setPulseUs(uint32_t widthUs) = 0;

  /// Stop sending pulses, leaving the servo unpowered.
  virtual void stop() = 0;

protected:
  ~PwmOutput() = default;
};

} // namespace core
