/// @file
/// Shared test fake for core::PwmOutput.

#pragma once

#include "core/hw/pwm_output.hpp"

#include <cstdint>
#include <vector>

namespace test
{

/// One call made on a FakePwmOutput.
struct PwmCall_t
{
  /// Which method was called.
  enum class Kind : uint8_t
  {
    SET_PULSE, ///< `setPulseUs(widthUs)`.
    STOP,      ///< `stop()`.
  };

  Kind kind{};        ///< Which method was called.
  uint32_t widthUs{}; ///< Width passed to `setPulseUs`, in µs; 0 for `stop`.

  friend bool operator==(const PwmCall_t&, const PwmCall_t&) = default;
};

/// Records every call so a test can assert the exact output sequence, including `stop()`.
class FakePwmOutput final : public core::PwmOutput
{
public:
  /// Record a SET_PULSE call.
  ///
  /// @param[in] widthUs the pulse width, in µs.
  void setPulseUs(uint32_t widthUs) override
  {
    m_calls.push_back({.kind = PwmCall_t::Kind::SET_PULSE, .widthUs = widthUs});
  }

  /// Record a STOP call.
  void stop() override { m_calls.push_back({.kind = PwmCall_t::Kind::STOP}); }

  /// @copydoc m_calls
  [[nodiscard]] const std::vector<PwmCall_t>& calls() const { return m_calls; }

private:
  /// Every call so far, oldest first; the index is the call index.
  std::vector<PwmCall_t> m_calls;
};

} // namespace test
