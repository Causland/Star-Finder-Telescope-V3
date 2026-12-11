/// @file
/// Shared test fake for core::ImuSensor.

#pragma once

#include "core/hw/imu_sensor.hpp"

#include <optional>

namespace test
{

/// Returns whatever sample the test set, on every call.
///
/// The control loop reads once per tick, so a test sets the sample before each tick:
/// `std::nullopt`, a repeated `atUs`, or an acceleration far from 1 g cover the error cases.
class FakeImuSensor final : public core::ImuSensor
{
public:
  /// Get the sample the test set.
  ///
  /// @return the last value passed to `setSample`, or `std::nullopt` if none.
  [[nodiscard]] std::optional<core::ImuSample_t> read() override { return m_sample; }

  /// Set the value `read()` returns from now on.
  ///
  /// @param[in] sample the sample, or `std::nullopt` for "nothing read yet".
  void setSample(const std::optional<core::ImuSample_t>& sample) { m_sample = sample; }

private:
  std::optional<core::ImuSample_t> m_sample; ///< Value returned by `read()`.
};

} // namespace test
