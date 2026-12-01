/// @file
/// The safety supervisor: owns the operating mode and decides every axis permit.

#pragma once

#include "core/axis_id.hpp"
#include "core/link_state.hpp"
#include "core/permit.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace core
{

/// Operating mode of the telescope.
enum class Mode : uint8_t
{
  HOLD,       ///< Az/el outputs off; focus may move. The boot mode.
  MANUAL,     ///< Az/el follow manual control.
  TRAJECTORY, ///< Az/el follow the trajectory executor.
  FAULT,      ///< Latched fault; every output off until ClearFault.
  UPDATING,   ///< OTA in progress; every output off.
};

/// What caused a fault.
enum class FaultKind : uint8_t
{
  FEEDBACK_LOST,      ///< An axis reported `feedbackOk == false`.
  IMU_IMPLAUSIBLE,    ///< The IMU was implausible for longer than the timeout.
  LIMIT_SWITCH_STUCK, ///< Both limit switches of one axis were active at once.
};

/// Why the telescope is in Fault.
struct FaultReason_t
{
  FaultKind kind{};           ///< The cause.
  std::optional<AxisId> axis; ///< The axis involved, or none for `IMU_IMPLAUSIBLE`.

  /// Field-wise equality.
  friend bool operator==(const FaultReason_t&, const FaultReason_t&) = default;
};

/// A request the supervisor decides: a mode request or a gate check.
enum class SupervisorRequest : uint8_t
{
  START_TRAJECTORY, ///< Hold or Manual → Trajectory; needs a non-empty buffer.
  ABORT_TRAJECTORY, ///< Trajectory → Hold.
  ENTER_MANUAL,     ///< Hold → Manual, or a new target in Manual.
  STOP_MANUAL,      ///< Manual → Hold.
  CLEAR_FAULT,      ///< Fault → Hold, once no fault condition is active.
  BEGIN_UPDATE,     ///< Hold → Updating.
  CONFIG_SAVE,      ///< Gate: may the config be saved now? Never changes the mode.
  FOCUS_MOVE,       ///< Gate: may focus get a new target now? Never changes the mode.
};

/// Why the supervisor refused a request. The command dispatcher maps these to the wire
/// `RejectReason` in `proto/command.proto`.
enum class RejectReason : uint8_t
{
  WRONG_MODE,             ///< The request is not allowed in the current mode.
  TRAJECTORY_EMPTY,       ///< StartTrajectory with an empty buffer.
  ABORT_TRAJECTORY_FIRST, ///< EnterManual during a trajectory.
  STOP_MOTION_FIRST,      ///< BeginUpdate in Manual or Trajectory.
  CLEAR_FAULT_FIRST,      ///< BeginUpdate in Fault.
  NOT_IN_FAULT,           ///< ClearFault outside Fault.
  FAULT_ACTIVE,           ///< ClearFault while a fault condition is still active.
  AXES_MOVING,            ///< ConfigSave while an axis may be moving.
};

/// The decision on one request: accepted (has a value) or refused with a reason.
using RequestResult = std::expected<void, RejectReason>;

/// Most requests decided in one step; equals the control loop's intent-queue capacity.
inline constexpr std::size_t MAX_REQUESTS_PER_STEP{8};

/// Speed and acceleration caps for one axis.
struct AxisCaps_t
{
  double maxRateDps{};   ///< Speed cap, in °/s.
  double maxAccelDps2{}; ///< Acceleration cap, in °/s².
};

/// The supervisor's configuration section.
///
/// The config store keeps every value within its compiled-in hard bounds, so the
/// supervisor uses the caps as given.
struct SupervisorConfig_t
{
  double horizonLimitDeg{};      ///< Lowest tube elevation for downward motion, in degrees.
  double horizonHysteresisDeg{}; ///< Rise above the limit needed to release it, in degrees.
  std::array<AxisCaps_t, AXIS_COUNT> caps; ///< Per-axis caps, indexed by `AxisId`.
  uint64_t imuImplausibleTimeoutUs{};      ///< Implausible IMU for longer than this is a fault.
  uint64_t settleTimeoutUs{}; ///< After the last point, a trajectory ends by this time.
};

/// A pair of limit switches on one axis; true means active.
struct LimitSwitches_t
{
  bool low{};  ///< Low switch: blocks negative motion.
  bool high{}; ///< High switch: blocks positive motion.
};

/// Everything the supervisor reads in one step, as plain values.
struct SupervisorInputs_t
{
  std::array<bool, AXIS_COUNT> feedbackOk{};      ///< Per axis, from this tick's `Axis::measure`.
  std::array<LimitSwitches_t, AXIS_COUNT> limits; ///< Per axis; az has none (both false).
  double tubeElevationDeg{};                      ///< Tube elevation from the IMU, in degrees.
  bool imuPlausible{};              ///< False when `tubeElevationDeg` cannot be trusted.
  LinkState link{};                 ///< Latest link state.
  bool trajectoryBufferEmpty{};     ///< True when the executor holds no points.
  bool trajectoryEndReached{};      ///< True once `now` is past the last point.
  uint64_t trajectoryLastPointUs{}; ///< Time of the last buffered point, in µs.
  bool focusTargetActive{};         ///< True while focus control has a target.
  bool azSettled{};                 ///< Az shaper output has reached its target.
  bool elSettled{};                 ///< El shaper output has reached its target.
  bool otaFailed{};                 ///< The OTA session failed.
  /// Requests drained from the intent queue, in queue order; at most
  /// `MAX_REQUESTS_PER_STEP`.
  std::span<const SupervisorRequest> requests;
};

/// Everything the supervisor decides in one step.
struct SupervisorOutputs_t
{
  Mode mode{};                              ///< Mode after this step.
  std::optional<FaultReason_t> faultReason; ///< The latched cause while in Fault.
  std::array<Permit_t, AXIS_COUNT> permits; ///< Per axis, indexed by `AxisId`.
  bool horizonLimited{};                    ///< Downward elevation is blocked by the horizon rule.
  bool clearTrajectory{};                   ///< The control loop must clear the trajectory buffer.
  bool clearFocus{};                        ///< The control loop must clear the focus target.
  /// One result per request, in the same order; the first `resultCount` are valid.
  std::array<RequestResult, MAX_REQUESTS_PER_STEP> results;
  std::size_t resultCount{}; ///< Number of valid entries in `results`.
};

/// Owns the operating mode and makes every safety decision on the telescope.
///
/// A pure state machine (docs/architecture/core/safety-supervisor.md): each step takes
/// the tick's inputs and pending requests and decides the mode, the fault reason, and one
/// permit per axis. It does no I/O, reads no clock, and moves nothing; the control loop
/// applies its outputs.
class SafetySupervisor
{
public:
  /// Create a supervisor in Hold.
  ///
  /// @param[in] config the supervisor's configuration section.
  explicit SafetySupervisor(const SupervisorConfig_t& config);

  /// Replace the configuration; takes effect on the next step. The mode is kept.
  ///
  /// @param[in] config the supervisor's configuration section.
  void apply(const SupervisorConfig_t& config);

  /// Decide this tick's mode, permits, and request results. Call once per tick, after
  /// the inputs are read.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] inputs this tick's inputs; at most `MAX_REQUESTS_PER_STEP` requests.
  ///
  /// @return the decisions for this tick.
  [[nodiscard]] SupervisorOutputs_t step(uint64_t nowUs, const SupervisorInputs_t& inputs);

private:
  /// Track how long the IMU has been implausible, and the horizon latch.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] inputs this tick's inputs.
  void updateImu(uint64_t nowUs, const SupervisorInputs_t& inputs);

  /// The first fault condition active now, in the spec's order.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] inputs this tick's inputs.
  ///
  /// @return the active cause, or none.
  [[nodiscard]] std::optional<FaultReason_t> activeFault(uint64_t nowUs,
                                                         const SupervisorInputs_t& inputs) const;

  /// Leave the current mode for Hold when the link, OTA, or trajectory end says so.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] inputs this tick's inputs.
  /// @param[in,out] out this step's outputs; clear flags are set.
  void applyAutomaticTransitions(uint64_t nowUs, const SupervisorInputs_t& inputs,
                                 SupervisorOutputs_t& out);

  /// Decide one request against the mode as it stands.
  ///
  /// @param[in] request the request.
  /// @param[in] inputs this tick's inputs.
  /// @param[in] fault the fault condition active now, or none.
  /// @param[in,out] out this step's outputs; clear flags are set.
  ///
  /// @return accepted, or the refusal reason.
  [[nodiscard]] RequestResult decide(SupervisorRequest request, const SupervisorInputs_t& inputs,
                                     const std::optional<FaultReason_t>& fault,
                                     SupervisorOutputs_t& out);

  /// Change mode and set the clear flags the change requires.
  ///
  /// @param[in] next the new mode.
  /// @param[in,out] out this step's outputs.
  void changeMode(Mode next, SupervisorOutputs_t& out);

  /// The permits for the current mode, switches, and horizon latch.
  ///
  /// @param[in] inputs this tick's inputs.
  ///
  /// @return one permit per axis.
  [[nodiscard]] std::array<Permit_t, AXIS_COUNT> permits(const SupervisorInputs_t& inputs) const;

  SupervisorConfig_t m_config;                     ///< The supervisor's configuration section.
  Mode m_mode{Mode::HOLD};                         ///< The current mode.
  std::optional<FaultReason_t> m_faultReason;      ///< The latched cause while in Fault.
  std::optional<uint64_t> m_imuImplausibleSinceUs; ///< First implausible tick, or none.
  bool m_horizonLatched{}; ///< Downward elevation blocked until above limit + hysteresis.
};

} // namespace core
