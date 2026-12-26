/// @file
/// The simulated mount: three servos, their gearing, mechanical ends, and feedback signals.

#pragma once

#include "core/axis_id.hpp"
#include "core/hw/pulse_capture.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>

namespace sim
{

/// One continuous-rotation servo with a Parallax Feedback 360 encoder.
///
/// The defaults are the bench servo, as the firmware's default calibration has it.
struct ServoParams_t
{
  uint32_t centerUs{1506};         ///< Pulse width that stops the servo, in µs.
  uint32_t deadbandUs{30};         ///< Half-width of the band around center that does not turn.
  uint32_t fullSpeedOffsetUs{220}; ///< Offset from center that reaches full speed, in µs.
  double maxSpeedDps{710.0};       ///< Shaft speed at full speed, in °/s.
  /// Time constant of the shaft speed's first-order lag toward the commanded speed, in µs;
  /// 0 reaches the commanded speed at once.
  uint64_t lagTimeConstantUs{40'000};
  /// Half-width of the uniform noise added to a nonzero commanded speed, in °/s; 0 is none.
  double speedNoiseDps{5.0};
  uint64_t speedNoiseIntervalUs{20'000}; ///< How long one noise value lasts, in µs.
  uint32_t feedbackPeriodUs{1099};       ///< Period of the feedback signal (about 910 Hz), in µs.
  double dutyMin{0.029};                 ///< Feedback duty cycle at the end of a turn (360°).
  double dutyMax{0.971};                 ///< Feedback duty cycle at the start of a turn (0°).
  /// Largest error added to each feedback period's high time, in µs: each period gets a
  /// whole number from -this to +this. 0 is none.
  uint32_t feedbackJitterUs{1};
};

/// One end of an axis's travel.
enum class LimitEnd : uint8_t
{
  LOW,  ///< The low-angle end; its switch blocks negative motion in the firmware.
  HIGH, ///< The high-angle end; its switch blocks positive motion in the firmware.
};

/// One end of an axis's travel: a hard stop and the limit switch just inside it.
struct AxisEnd_t
{
  /// True axis angle the axis cannot pass, in degrees, or none for no stop.
  std::optional<double> stopDeg;
  /// True axis angle at and beyond which the switch is pressed, in degrees, or none for no
  /// switch (never pressed).
  std::optional<double> switchDeg;
};

/// The side a constant load, such as an unbalanced tube, keeps an axis's gears pressed to.
enum class GearLoad : int8_t
{
  LOW = -1, ///< The load pulls the axis toward its low-angle end.
  NONE = 0, ///< Balanced: the axis stays where the gears last pushed it.
  HIGH = 1, ///< The load pulls the axis toward its high-angle end.
};

/// One axis of the mount: a servo, its gearing to the axis, and its mechanical ends.
struct AxisParams_t
{
  ServoParams_t servo;    ///< The axis's servo.
  double gearRatio{1.0};  ///< Shaft turns per axis turn.
  bool reversed{};        ///< The axis turns the other way from the shaft.
  double startDeg{};      ///< True axis angle at startup, in degrees; kept within the stops.
  double startShaftDeg{}; ///< Shaft angle within its turn at startup, in degrees.
  AxisEnd_t low;          ///< The low-angle end of travel.
  AxisEnd_t high;         ///< The high-angle end of travel.
  /// Total free play of the gears, in degrees of the axis: the axis stays within half of it
  /// either side of where the gears are. The servo's feedback does not show it. Not below 0.
  double backlashDeg{};
  GearLoad gearLoad{GearLoad::NONE}; ///< The side of the play that a load keeps the axis on.
  /// How fast the load turns the axis, toward its side, while nothing drives the servo, in °/s;
  /// 0 when the servo holds the load. No effect without a load. Not below 0.
  double sagDps{};
  /// Whether a pulse in the servo's deadband holds the load. If not, only a pulse that turns the
  /// servo resists it.
  bool centerHolds{true};
};

/// The whole mount.
struct MountParams_t
{
  std::array<AxisParams_t, core::AXIS_COUNT> axes; ///< Per axis, indexed by `core::AxisId`.
  uint64_t seed{1}; ///< Seed of the speed noise and feedback jitter; same seed, same run.
};

/// True state of one axis.
struct AxisTruth_t
{
  double axisDeg{};                    ///< True axis angle, gear play included, in degrees.
  double shaftDeg{};                   ///< Shaft angle since startup, multi-turn, in degrees.
  double shaftSpeedDps{};              ///< Shaft speed, in °/s.
  std::optional<uint32_t> pulseUs;     ///< Pulse width driving the servo, or none when unpowered.
  double commandedSpeedDps{};          ///< Shaft speed the pulse drives, before noise, in °/s.
  bool lowSwitch{};                    ///< The low limit switch reads pressed (stuck or not).
  bool highSwitch{};                   ///< The high limit switch reads pressed (stuck or not).
  std::optional<bool> lowSwitchStuck;  ///< Injected: the low switch reads this, or none.
  std::optional<bool> highSwitchStuck; ///< Injected: the high switch reads this, or none.
  bool atLowStop{};                    ///< The axis is against its low hard stop.
  bool atHighStop{};                   ///< The axis is against its high hard stop.
  bool feedbackLost{};                 ///< Injected: the feedback signal has stopped.
};

/// True state of the mount at one time.
struct MountTruth_t
{
  uint64_t atUs{};                                  ///< Telescope time, in µs.
  std::array<AxisTruth_t, core::AXIS_COUNT> axes{}; ///< Per axis.
};

/// The mount's physics. The hardware adapters drive and read it, passing the telescope time; each
/// call first advances the mount to that time (a time earlier than the last is taken as the
/// last). The motion depends only on the times of the pulse changes, not on how often the mount
/// is read, and the noise and jitter are a function of the seed and the time. Thread-safe.
class Mount
{
public:
  /// Start the mount at its startup pose, every servo unpowered and at rest.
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

  /// Stop driving one servo; it slows to a stop with its lag.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] axis the axis.
  void stopPulses(uint64_t nowUs, core::AxisId axis);

  /// The servo's latest complete feedback period.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] axis the axis.
  ///
  /// @return the period, timed as `core::PulseCapture` reports it, or none before the first
  ///         period ends. While the feedback is lost, the last period before the loss.
  [[nodiscard]] std::optional<core::PulseSample_t> feedback(uint64_t nowUs, core::AxisId axis);

  /// Whether a limit switch reads pressed: at or beyond its position, or as injected.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] axis the axis.
  /// @param[in] end the switch's end.
  ///
  /// @return true when pressed; always false for an end with no switch.
  [[nodiscard]] bool limitSwitch(uint64_t nowUs, core::AxisId axis, LimitEnd end);

  /// Inject or end a feedback loss: while lost, the signal has no edges, so `feedback` keeps
  /// returning the last period before the loss.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] axis the axis.
  /// @param[in] lost true to stop the signal, false to restore it.
  void setFeedbackLost(uint64_t nowUs, core::AxisId axis, bool lost);

  /// Inject or end a stuck limit switch.
  ///
  /// @param[in] axis the axis.
  /// @param[in] end the switch's end.
  /// @param[in] stuckValue what the switch reads from now on, or none to read the axis again.
  void setSwitchStuck(core::AxisId axis, LimitEnd end, std::optional<bool> stuckValue);

  /// @param[in] nowUs the telescope time, in µs.
  /// @return the true state at that time.
  [[nodiscard]] MountTruth_t truth(uint64_t nowUs);

private:
  /// Per-axis state.
  struct AxisState_t
  {
    double shaftDeg{};                 ///< Shaft angle since startup, multi-turn, in degrees.
    double shaftSpeedDps{};            ///< Shaft speed, in °/s.
    double axisDeg{};                  ///< True axis angle, in degrees.
    double gearStartDeg{};             ///< Where the gears are at startup, in axis degrees.
    std::optional<uint32_t> pulseUs;   ///< Pulse width driving the servo, or none.
    std::optional<double> minShaftDeg; ///< Lowest shaft angle the stops allow, or none.
    std::optional<double> maxShaftDeg; ///< Highest shaft angle the stops allow, or none.
    bool feedbackLost{};               ///< Injected: the feedback signal has stopped.
    /// While the feedback is lost: the last period before the loss, or none if there was none.
    std::optional<core::PulseSample_t> frozenFeedback;
    std::array<std::optional<bool>, 2> switchStuck{}; ///< Per `LimitEnd`: injected value.
  };

  /// Advance every axis to a time. The caller holds `m_mutex`.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  ///
  /// @return the time advanced to, in µs: `nowUs`, or the last time if that is later.
  uint64_t advanceLocked(uint64_t nowUs);

  /// Advance one axis by one step over which its commanded speed is constant.
  ///
  /// @param[in] axis an axis index.
  /// @param[in] fromUs the step's start, in µs.
  /// @param[in] toUs the step's end, in µs.
  void stepAxisLocked(std::size_t axis, uint64_t fromUs, uint64_t toUs);

  /// @param[in] axis an axis index.
  /// @param[in] atUs the time the state is at, in µs.
  /// @return the latest complete feedback period at that time, ignoring a loss. The caller
  ///         holds `m_mutex`.
  [[nodiscard]] std::optional<core::PulseSample_t> liveFeedbackLocked(std::size_t axis,
                                                                      uint64_t atUs) const;

  /// @param[in] axis an axis index.
  /// @param[in] end the switch's end.
  /// @return whether the switch reads pressed now. The caller holds `m_mutex`.
  [[nodiscard]] bool switchLocked(std::size_t axis, LimitEnd end) const;

  /// @param[in] axis an axis index.
  /// @return the shaft speed the axis's load turns its servo at now, in °/s; 0 while the servo or
  ///         a stop holds the load. The caller holds `m_mutex`.
  [[nodiscard]] double sagSpeedDpsLocked(std::size_t axis) const;

  /// Move the axis to where the gears, the load, and the stops put it, after the shaft has
  /// moved. The caller holds `m_mutex`.
  ///
  /// @param[in] axis an axis index.
  void moveAxisLocked(std::size_t axis);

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
/// @return the shaft speed the pulse drives, without noise, in °/s; positive means the angle the
///         feedback reports increases.
[[nodiscard]] double commandedSpeedDps(const ServoParams_t& servo, std::optional<uint32_t> pulseUs);

} // namespace sim
