/// @file
/// Feedback 360 duty cycle to a continuous multi-turn shaft angle.

#pragma once

#include "core/hw/pulse_capture.hpp"

#include <cstdint>
#include <optional>

namespace core
{

/// Calibration and limits for one ShaftUnwrapper.
struct ShaftUnwrapperConfig_t
{
  double dutyMin{};          ///< Duty cycle (0–1) at the end of a turn (≈ 0.029 per datasheet).
  double dutyMax{};          ///< Duty cycle (0–1) at the start of a turn (≈ 0.971 per datasheet).
  uint32_t periodMinUs{};    ///< Shortest valid feedback period, in µs.
  uint32_t periodMaxUs{};    ///< Longest valid feedback period, in µs.
  uint64_t staleTimeoutUs{}; ///< Oldest sample still accepted, as an age at `now`, in µs.
  double maxShaftSpeedDps{}; ///< Fastest the shaft can turn (datasheet plus margin), in °/s.
};

/// One unwrapper output.
struct ShaftAngle_t
{
  double angleDeg{}; ///< Shaft angle since the first sample, in degrees, counting whole turns.
  uint32_t epoch{};  ///< How many times the turn count has been lost since startup.
  bool feedbackOk{}; ///< False when this update had no usable, unambiguous sample.
};

/// Turns Feedback 360 duty-cycle samples into a continuous multi-turn shaft angle.
///
/// The angle is relative to the shaft position at the first valid sample and rises when
/// the servo is driven with a pulse above center. Turns are counted by watching the
/// angle cross 0°/360°. If too much time passes between two samples for that to be
/// certain, the turn count may be wrong: the update reports `feedbackOk == false` and
/// increments `epoch`, and the angle carries on from the newest sample (D34).
class ShaftUnwrapper
{
public:
  /// Create an unwrapper that has seen no samples.
  ///
  /// @param[in] config calibration and limits.
  explicit ShaftUnwrapper(const ShaftUnwrapperConfig_t& config);

  /// Replace the calibration and limits; takes effect on the next update.
  ///
  /// @param[in] config calibration and limits.
  void apply(const ShaftUnwrapperConfig_t& config);

  /// Unwrap the newest sample. Call once per control tick, in every mode.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] sample the newest sample from PulseCapture, or `std::nullopt` if none yet.
  ///
  /// @return the shaft angle. When `feedbackOk` is false, the angle is the last good one
  ///         (or the re-seeded one after an ambiguous gap).
  [[nodiscard]] ShaftAngle_t update(uint64_t nowUs, std::optional<PulseSample_t> sample);

private:
  /// Shaft angle within one turn for a sample.
  ///
  /// @param[in] sample the sample to read.
  ///
  /// @return the angle in [0, 360) degrees, or `std::nullopt` if the sample is invalid.
  [[nodiscard]] std::optional<double> shaftDeg(const PulseSample_t& sample) const;

  /// The angle and epoch held now, with this update's feedback verdict.
  ///
  /// @param[in] feedbackOk whether this update had a usable, unambiguous sample.
  ///
  /// @return the unwrapper output.
  [[nodiscard]] ShaftAngle_t snapshotWith(bool feedbackOk) const;

  ShaftUnwrapperConfig_t m_config; ///< Calibration and limits.
  bool m_seeded{};                 ///< True once a valid sample has been unwrapped.
  double m_originDeg{};            ///< Shaft angle within a turn at the first valid sample.
  double m_lastShaftDeg{};         ///< Shaft angle within a turn at the last unwrapped sample.
  uint64_t m_lastAtUs{};           ///< `atUs` of the last unwrapped sample.
  int32_t m_turns{};               ///< Whole turns counted since the first valid sample.
  uint32_t m_epoch{};              ///< How many times the turn count has been lost.
};

} // namespace core
