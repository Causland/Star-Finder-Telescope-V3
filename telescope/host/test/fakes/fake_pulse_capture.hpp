/// @file
/// Shared test fake for core::PulseCapture.

#pragma once

#include "core/hw/pulse_capture.hpp"

#include <optional>

namespace test
{

/// Returns whatever sample the test set, on every call.
///
/// The axis reads once per tick, so a test sets the sample before each step:
/// `std::nullopt`, a stale `atUs`, or an out-of-range duty cycle cover the error cases.
class FakePulseCapture final : public core::PulseCapture
{
public:
  /// Get the sample the test set.
  ///
  /// @return the last value passed to `setSample`, or `std::nullopt` if none.
  [[nodiscard]] std::optional<core::PulseSample_t> latest() override { return m_sample; }

  /// Set the value `latest()` returns from now on.
  ///
  /// @param[in] sample the sample, or `std::nullopt` for "nothing captured".
  void setSample(std::optional<core::PulseSample_t> sample) { m_sample = sample; }

private:
  std::optional<core::PulseSample_t> m_sample; ///< Value returned by `latest()`.
};

} // namespace test
