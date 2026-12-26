/// @file
/// The control loop: runs one control tick in a fixed order and publishes its snapshots.

#pragma once

#include "core/axis/axis.hpp"
#include "core/axis_id.hpp"
#include "core/hw/digital_input.hpp"
#include "core/hw/firmware_update_target.hpp"
#include "core/hw/imu_sensor.hpp"
#include "core/hw/pulse_capture.hpp"
#include "core/hw/pwm_output.hpp"
#include "core/imu/imu.hpp"
#include "core/link_state.hpp"
#include "core/ota/ota_session.hpp"
#include "core/reject_reason.hpp"
#include "core/setpoint/focus_control.hpp"
#include "core/setpoint/manual_control.hpp"
#include "core/setpoint/shaper.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/trajectory/trajectory_executor.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

namespace core
{

/// Most intents the queue holds; equals the most requests the supervisor decides per step.
inline constexpr std::size_t INTENT_QUEUE_CAPACITY{MAX_REQUESTS_PER_STEP};

/// Most points in one `TrajectoryAppend`, as bounded on the wire (`proto/command.options`).
inline constexpr std::size_t MAX_APPEND_POINTS{32};

/// Configuration sections of the components in the tick.
struct ControlLoopConfig_t
{
  SupervisorConfig_t supervisor;                  ///< Safety supervisor.
  ImuConfig_t imu;                                ///< Tube elevation.
  std::array<AxisConfig_t, AXIS_COUNT> axes;      ///< Per axis, indexed by `AxisId`.
  std::array<ShaperConfig_t, AXIS_COUNT> shapers; ///< Per axis, indexed by `AxisId`.
};

/// Append points to the trajectory buffer; decided by the executor in step 1.
struct TrajectoryAppendIntent_t
{
  uint32_t id{};                                           ///< Trajectory id.
  std::array<TrajectoryPoint_t, MAX_APPEND_POINTS> points; ///< The batch; first `count` valid.
  std::size_t count{};                                     ///< Number of valid points.
};

/// Hold or Manual → Trajectory.
struct StartTrajectoryIntent_t
{
};

/// Trajectory → Hold.
struct AbortTrajectoryIntent_t
{
};

/// Start or replace a manual move (rate or go-to).
struct ManualMoveIntent_t
{
  ManualTarget target; ///< The move.
};

/// Manual → Hold.
struct StopManualIntent_t
{
};

/// Move focus (go-to or jog).
struct FocusIntent_t
{
  FocusMove_t move{}; ///< The move.
};

/// Fault → Hold.
struct ClearFaultIntent_t
{
};

/// Apply a validated configuration; single owner, applied in step 1.
struct ApplyConfigIntent_t
{
  ControlLoopConfig_t config{}; ///< The whole configuration, already validated.
};

/// May the configuration be saved now? The supervisor's `CONFIG_SAVE` gate.
struct SaveConfigIntent_t
{
};

/// Hold → Updating; the update gate starts the session when the supervisor accepts.
struct BeginUpdateIntent_t
{
  uint32_t sizeBytes{};  ///< Announced image size.
  Sha256Digest sha256{}; ///< Announced image digest.
};

/// A command for an owner in the tick.
using IntentBody =
    std::variant<TrajectoryAppendIntent_t, StartTrajectoryIntent_t, AbortTrajectoryIntent_t,
                 ManualMoveIntent_t, StopManualIntent_t, FocusIntent_t, ClearFaultIntent_t,
                 ApplyConfigIntent_t, SaveConfigIntent_t, BeginUpdateIntent_t>;

/// A queued intent and the tag its result is returned under.
struct Intent_t
{
  uint32_t tag{};  ///< Chosen by the submitter (the dispatcher's request id); echoed back.
  IntentBody body; ///< The command.
};

// The ESP32 runtime's FreeRTOS intent queue holds 16 intents; keep it at most 16 KiB.
static_assert(sizeof(Intent_t) <= 1024, "an intent grew past the queue's budget");

/// The result of one intent, stamped with the tick that decided it.
struct IntentResult_t
{
  uint32_t tag{};       ///< The intent's tag.
  RequestResult result; ///< Accepted, or the refusal reason.
  uint64_t nowUs{};     ///< The deciding tick's time, in µs.
};

/// Inputs from outside the tick, read once per tick (step 2): snapshots of the link and OTA,
/// which run outside it.
struct TickInputs_t
{
  LinkState link{LinkState::DISCONNECTED}; ///< Latest link state.
  bool updateActive{};                     ///< An update is in progress.
};

/// One consistent set of the tick's state, published at the end of each tick.
struct ControlSnapshot_t
{
  uint64_t nowUs{};                              ///< The tick's time, in µs.
  SupervisorOutputs_t supervisor;                ///< Mode, fault, permits, request results.
  std::array<AxisSnapshot_t, AXIS_COUNT> axes;   ///< Per axis, indexed by `AxisId`.
  std::array<ShaperOutput_t, AXIS_COUNT> shaped; ///< Per axis shaped setpoint and settled.
  TrajectorySnapshot_t trajectory{};             ///< Trajectory buffer state.
  ImuSnapshot_t imu;                             ///< Raw vectors, tube elevation, plausibility.
  std::optional<ManualTarget> manual;            ///< Current manual move, or none.
  std::optional<double> focusTargetDeg;          ///< Current focus target, in degrees, or none.
  uint32_t overruns{};                           ///< Ticks reported as overrun since boot.
};

/// One axis's hardware.
struct AxisHardware
{
  PulseCapture& capture; ///< Servo feedback.
  PwmOutput& pwm;        ///< Servo pulse output.
};

/// The hardware the tick reads and drives; everything must outlive the control loop.
// NOLINTNEXTLINE(cppcoreguidelines-pro-type-member-init): az/el/focus are references; ota defaults.
struct ControlLoopHardware
{
  AxisHardware az;         ///< Azimuth servo.
  AxisHardware el;         ///< Elevation servo.
  AxisHardware focus;      ///< Focus servo.
  DigitalInput& elLow;     ///< Elevation low limit switch.
  DigitalInput& elHigh;    ///< Elevation high limit switch.
  DigitalInput& focusLow;  ///< Focus low limit switch.
  DigitalInput& focusHigh; ///< Focus high limit switch.
  ImuSensor& imu;          ///< Tube accelerometer and magnetometer.
  /// Starts firmware updates; none refuses every `BeginUpdateIntent_t`.
  FirmwareUpdateGate* ota{};
};

/// Runs one control tick in a fixed order (docs/architecture/core/control-loop.md).
///
/// Owns the motion and safety components, moves values between them, applies queued
/// intents, and publishes one snapshot set per tick. It decides nothing itself (the
/// supervisor does) and does not schedule itself: the caller reads the clock once and
/// calls `tick`. It is not thread-safe; the execution model makes `submit`, the results,
/// and `snapshot` safe to cross threads.
class ControlLoop
{
public:
  /// Create a control loop in Hold with nothing measured and every output stopped.
  ///
  /// @param[in] config the configuration sections.
  /// @param[in] hardware the hardware; must outlive the control loop.
  ControlLoop(const ControlLoopConfig_t& config, const ControlLoopHardware& hardware);

  /// Queue an intent for the next tick.
  ///
  /// @param[in] intent the intent.
  ///
  /// @return accepted when queued; `BUSY` when the queue is full.
  [[nodiscard]] RequestResult submit(const Intent_t& intent);

  /// Run one control tick.
  ///
  /// @param[in] nowUs the current telescope time, in µs, read once by the caller.
  /// @param[in] inputs this tick's inputs from outside the tick.
  ///
  /// @return one result per intent drained this tick, in queue order; valid until the
  ///         next tick.
  std::span<const IntentResult_t> tick(uint64_t nowUs, const TickInputs_t& inputs);

  /// Count a tick that took longer than its period.
  void noteOverrun();

  /// The snapshot set published by the last tick.
  ///
  /// @return the snapshots.
  [[nodiscard]] const ControlSnapshot_t& snapshot() const;

private:
  /// Step 1: answer single-owner intents and collect the supervisor's requests.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return the requests, in queue order.
  std::span<const SupervisorRequest> drainIntents(uint64_t nowUs);

  /// Step 1: give every component in the tick its section of a new configuration.
  ///
  /// @param[in] config the validated configuration.
  void applyConfig(const ControlLoopConfig_t& config);

  /// Step 4: call the second owner of each accepted request, then apply the clear flags.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] out the supervisor's decisions.
  void applyDecisions(uint64_t nowUs, const SupervisorOutputs_t& out);

  /// Step 5: the az/el target for the mode.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] out this tick's supervisor outputs: the mode, and the elevation permit.
  ///
  /// @return the target, or none.
  std::optional<AzEl_t> azElTarget(uint64_t nowUs, const SupervisorOutputs_t& out);

  SafetySupervisor m_supervisor;            ///< Mode and permits.
  Imu m_imu;                                ///< Tube elevation.
  TrajectoryExecutor m_executor;            ///< Trajectory buffer.
  ManualControl m_manual;                   ///< Manual az/el target.
  FocusControl m_focus;                     ///< Focus target.
  std::array<Shaper, AXIS_COUNT> m_shapers; ///< Per axis, indexed by `AxisId`.
  std::array<Axis, AXIS_COUNT> m_axes;      ///< Per axis, indexed by `AxisId`.
  DigitalInput& m_elLow;                    ///< Elevation low limit switch.
  DigitalInput& m_elHigh;                   ///< Elevation high limit switch.
  DigitalInput& m_focusLow;                 ///< Focus low limit switch.
  DigitalInput& m_focusHigh;                ///< Focus high limit switch.
  ImuSensor& m_imuSensor;                   ///< Tube accelerometer and magnetometer.
  FirmwareUpdateGate* m_ota;                ///< Starts firmware updates, or none.

  std::array<Intent_t, INTENT_QUEUE_CAPACITY> m_queue;               ///< Intents for the next tick.
  std::size_t m_queued{};                                            ///< Number of queued intents.
  std::array<IntentResult_t, INTENT_QUEUE_CAPACITY> m_results;       ///< This tick's results.
  std::array<SupervisorRequest, INTENT_QUEUE_CAPACITY> m_requests{}; ///< This tick's requests.
  /// Queue position of each request, so its result goes to the right intent.
  std::array<std::size_t, INTENT_QUEUE_CAPACITY> m_requestIntent{};
  std::size_t m_requestCount{}; ///< Number of requests this tick.

  std::array<AxisSnapshot_t, AXIS_COUNT> m_measured; ///< This tick's measurements (step 2).
  ControlSnapshot_t m_snapshot; ///< Published set; also the previous tick's state.
};

} // namespace core
