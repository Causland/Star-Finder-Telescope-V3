/// @file
/// The simulated mount: three servos, their gearing, and their feedback signals.

#pragma once

#include "core/axis_id.hpp"
#include "core/hw/pulse_capture.hpp"

#include <array>
#include <cstdint>
#include <mutex>
#include <optional>

namespace sim
{

/// One continuous-rotation servo with a Parallax Feedback 360 encoder.
struct ServoParams_t
{
  uint32_t centerUs{1506};         ///< Pulse width that stops the servo, in µs.
  uint32_t deadbandUs{30};         ///< Half-width of the band around center that does not turn.
  uint32_t fullSpeedOffsetUs{220}; ///< Offset from center that reaches full speed, in µs.
  double maxSpeedDps{710.0};       ///< Shaft speed at full speed, in °/s.
  uint32_t feedbackPeriodUs{1099}; ///< Period of the feedback signal (about 910 Hz), in µs.
  double dutyMin{0.029};           ///< Feedback duty cycle at the end of a turn (360°).
  double dutyMax{0.971};           ///< Feedback duty cycle at the start of a turn (0°).
};

/// One axis of the mount: a servo and its gearing to the axis.
struct AxisParams_t
{
  ServoParams_t servo;    ///< The axis's servo.
  double gearRatio{1.0};  ///< Shaft turns per axis turn.
  bool reversed{};        ///< The axis turns the other way from the shaft.
  double startDeg{};      ///< True axis angle at startup, in degrees.
  double startShaftDeg{}; ///< Shaft angle within its turn at startup, in degrees.
};

/// The whole mount.
struct MountParams_t
{
  std::array<AxisParams_t, core::AXIS_COUNT> axes; ///< Per axis, indexed by `core::AxisId`.
};

/// True state of one axis.
struct AxisTruth_t
{
  double axisDeg{};                ///< True axis angle, in degrees.
  double shaftDeg{};               ///< Shaft angle since startup, multi-turn, in degrees.
  double shaftSpeedDps{};          ///< Shaft speed, in °/s.
  std::optional<uint32_t> pulseUs; ///< Pulse width driving the servo, or none when unpowered.
};

/// True state of the mount at one time.
struct MountTruth_t
{
  uint64_t atUs{};                                  ///< Telescope time, in µs.
  std::array<AxisTruth_t, core::AXIS_COUNT> axes{}; ///< Per axis.
};

/// The mount's physics. The hardware adapters drive and read it, passing the telescope time; each
/// call first advances the mount to that time (a time earlier than the last is taken as the
/// last). Thread-safe.
class Mount
{
public:
  /// Start the mount at its startup pose, every servo unpowered.
  ///
  /// @param[in] params the mount.
  explicit Mount(const MountParams_t& params);
  Mount(const Mount&) = delete;
  Mount& operator=(const Mount&) = delete;
  Mount(Mount&&) = delete;
  Mount& operator=(Mount&&) = delete;
  ~Mount() = default;

  /// Drive one servo with a pulse width from now on.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] axis the axis.
  /// @param[in] widthUs the pulse width, in µs.
  void setPulseUs(uint64_t nowUs, core::AxisId axis, uint32_t widthUs);

  /// Stop driving one servo.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] axis the axis.
  void stopPulses(uint64_t nowUs, core::AxisId axis);

  /// The servo's latest complete feedback period.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] axis the axis.
  ///
  /// @return the period, timed as `core::PulseCapture` reports it.
  [[nodiscard]] std::optional<core::PulseSample_t> feedback(uint64_t nowUs, core::AxisId axis);

  /// @param[in] nowUs the telescope time, in µs.
  /// @return the true state at that time.
  [[nodiscard]] MountTruth_t truth(uint64_t nowUs);

private:
  /// Per-axis state.
  struct AxisState_t
  {
    double shaftDeg{};               ///< Shaft angle since startup, multi-turn, in degrees.
    double shaftSpeedDps{};          ///< Shaft speed, in °/s.
    std::optional<uint32_t> pulseUs; ///< Pulse width driving the servo, or none.
  };

  /// Advance every axis to a time. The caller holds `m_mutex`.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  ///
  /// @return the time advanced to, in µs: `nowUs`, or the last time if that is later.
  uint64_t advanceLocked(uint64_t nowUs);

  /// @param[in] axis an axis index.
  /// @return the axis's true state. The caller holds `m_mutex`.
  [[nodiscard]] AxisTruth_t truthLocked(std::size_t axis) const;

  MountParams_t m_params;                             ///< The mount.
  std::mutex m_mutex;                                 ///< Guards the state below.
  uint64_t m_lastUs{};                                ///< Time the state is at, in µs.
  std::array<AxisState_t, core::AXIS_COUNT> m_axes{}; ///< Per axis.
};

/// @param[in] servo a servo.
/// @param[in] pulseUs the pulse driving it, or none when unpowered.
/// @return the shaft speed the pulse drives, in °/s; positive means the angle the feedback
///         reports increases.
[[nodiscard]] double commandedSpeedDps(const ServoParams_t& servo, std::optional<uint32_t> pulseUs);

} // namespace sim
