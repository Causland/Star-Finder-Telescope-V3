/// @file
/// Hardware interface for one servo's duty-cycle feedback signal.

#pragma once

#include <cstdint>
#include <optional>

namespace core
{

/// One complete period of a pulse signal, timed by hardware.
struct PulseSample_t
{
  uint32_t highUs{};   ///< Time the signal was high during the period, in µs.
  uint32_t periodUs{}; ///< Length of the full period, in µs.
  uint64_t atUs{};     ///< Telescope clock time of the period's falling edge, in µs.

  friend bool operator==(const PulseSample_t&, const PulseSample_t&) = default;
};

/// Latest duty-cycle measurement of a servo's feedback signal (Parallax Feedback 360).
///
/// Implementations are drivers only: they report the most recent complete period as
/// timed by hardware and never block. Judging the sample (stale, out of range) belongs
/// to the axis.
class PulseCapture
{
public:
  PulseCapture() = default;
  PulseCapture(const PulseCapture&) = delete;
  PulseCapture& operator=(const PulseCapture&) = delete;
  PulseCapture(PulseCapture&&) = delete;
  PulseCapture& operator=(PulseCapture&&) = delete;

  /// Get the most recent complete period.
  ///
  /// @return the newest sample, or `std::nullopt` if no full period has been captured
  ///         since startup. The same sample is returned until a newer one completes.
  [[nodiscard]] virtual std::optional<PulseSample_t> latest() = 0;

protected:
  ~PulseCapture() = default;
};

} // namespace core
