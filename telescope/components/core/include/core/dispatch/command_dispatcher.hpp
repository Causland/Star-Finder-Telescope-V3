/// @file
/// The command dispatcher: turns each wire request into a response or a control-loop intent.

#pragma once

#include "core/camera/camera_service.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/reject_reason.hpp"
#include "core/telemetry/telemetry.hpp"
#include "proto/command.pb.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <variant>

namespace core
{

/// Longest firmware version the `HelloReply` holds, plus its terminator.
inline constexpr std::size_t FIRMWARE_VERSION_SIZE{sizeof(starfinder_HelloReply::firmware_version)};

/// What `handle` produced: a response to send now, or an intent for the control loop.
using DispatchOutcome = std::variant<starfinder_Response, Intent_t>;

/// The dispatcher's counters.
struct DispatcherSnapshot_t
{
  uint32_t requests{}; ///< Requests handled.
  uint32_t rejected{}; ///< `Rejected` responses returned, from every path.
};

/// Validates each request's shape and gets it answered
/// (docs/architecture/core/command-dispatcher.md).
///
/// A translator: it holds no reference to the control loop. Immediate requests are answered by
/// `handle`, asking the owner directly where there is one (telemetry, the config store); queued
/// ones become an `Intent_t` that the caller submits, and the control loop's `IntentResult_t`
/// comes back through `complete`. One request is in flight at a time. No clock reads, no heap;
/// its only I/O is the config store's save, on completion of an accepted `ConfigSave`.
///
/// The in-flight request ends only through `complete` or `busy`; there is no reset. If the
/// connection drops after `submit`, the caller still passes that tick's result to
/// `complete` and discards the response before handling the next connection's requests.
class CommandDispatcher
{
public:
  /// Create a dispatcher with nothing in flight.
  ///
  /// @param[in] firmwareVersion the running image's version for `HelloReply`; truncated to
  ///            fit.
  /// @param[in] telemetry owner of the telemetry rate; must outlive the dispatcher.
  /// @param[in] config the config store; must outlive the dispatcher.
  /// @param[in] camera the camera commands; must outlive the dispatcher. With none, camera
  ///            requests are answered `unsupported`.
  CommandDispatcher(std::string_view firmwareVersion, Telemetry& telemetry, ConfigStore& config,
                    CameraControl* camera);

  /// Validate a request and answer it now, or turn it into an intent.
  ///
  /// Precondition: `!inFlight()`. An intent puts the request in flight until `complete`
  /// with its tag, or `busy`.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] request the decoded request.
  ///
  /// @return the response to send, or the intent to submit.
  [[nodiscard]] DispatchOutcome handle(uint64_t nowUs, const starfinder_Request& request);

  /// The response for the in-flight request's result.
  ///
  /// An accepted config change is committed to the config store, and a refused one
  /// discarded; an accepted `ConfigSave` writes the config, which blocks on flash.
  ///
  /// @param[in] result a result from the control loop's tick.
  ///
  /// @return the response; none when `result.tag` is not the in-flight request's.
  [[nodiscard]] std::optional<starfinder_Response> complete(const IntentResult_t& result);

  /// Refuse the in-flight request because the control loop's queue was full. A staged
  /// config change is discarded.
  ///
  /// Precondition: `inFlight()`.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return `rejected{busy}`.
  [[nodiscard]] starfinder_Response busy(uint64_t nowUs);

  /// Refuse a connection's first request because it was not `Hello`. Counts one request and
  /// one rejection; the in-flight request is untouched.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return `rejected{hello_first}`.
  [[nodiscard]] starfinder_Response helloFirst(uint64_t nowUs);

  /// Set the TCP port an accepted `OtaBegin` reply names.
  ///
  /// @param[in] port the OTA channel's port.
  void setOtaPort(uint16_t port);

  /// Whether a request is waiting for its intent's result.
  ///
  /// @return true while in flight.
  [[nodiscard]] bool inFlight() const;

  /// The counters.
  ///
  /// @return the snapshot.
  [[nodiscard]] DispatcherSnapshot_t snapshot() const;

private:
  /// What the in-flight request does on completion beyond its response.
  enum class InFlightKind : uint8_t
  {
    PLAIN,        ///< Nothing: the result is the response.
    APPLY_CONFIG, ///< Commit or discard the staged config.
    SAVE_CONFIG,  ///< Write the config if the supervisor allowed it.
    OTA_BEGIN,    ///< Reply with the OTA port if the update started.
  };

  /// The in-flight request.
  struct InFlight_t
  {
    uint32_t tag{};                         ///< The intent's tag.
    InFlightKind kind{InFlightKind::PLAIN}; ///< What completion does.
  };

  /// Put an intent in flight.
  ///
  /// @param[in] body the intent.
  /// @param[in] kind what completion does.
  ///
  /// @return the intent, with a new tag.
  Intent_t putInFlight(const IntentBody& body, InFlightKind kind);

  /// Answer a `ConfigSet`: stage the merged config and queue it, or reject it.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] set the request.
  ///
  /// @return `rejected{config_invalid: <field path>}`, or the intent.
  DispatchOutcome configSet(uint64_t nowUs, const starfinder_ConfigSet& set);

  /// The response for a completed config change or save.
  ///
  /// @param[in] kind what the in-flight request was.
  /// @param[in] result the tick's result.
  ///
  /// @return the response.
  starfinder_Response completeConfig(InFlightKind kind, const IntentResult_t& result);

  /// Validate a queued request's shape, then answer it at once or put it in flight.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] message the request's message.
  ///
  /// @return `rejected{invalid}`, or the intent.
  template <typename Message>
  DispatchOutcome queue(uint64_t nowUs, const Message& message);

  /// The rejection for a camera command the camera refused.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] reason why the camera refused.
  /// @param[in] field the request field named when `reason` is `OUT_OF_RANGE`.
  ///
  /// @return the response.
  starfinder_Response cameraRefusal(uint64_t nowUs, RejectReason reason, std::string_view field);

  /// A `Rejected` response, counted in the snapshot.
  ///
  /// @param[in] nowUs the telescope time, in µs.
  /// @param[in] reason the wire reason.
  /// @param[in] detail the field or request name, or empty; truncated to fit.
  ///
  /// @return the response.
  starfinder_Response reject(uint64_t nowUs, starfinder_RejectReason reason,
                             std::string_view detail = {});

  Telemetry& m_telemetry;                                      ///< Owner of the telemetry rate.
  ConfigStore& m_config;                                       ///< The configuration.
  CameraControl* m_camera;                                     ///< Camera commands, or none.
  std::array<char, FIRMWARE_VERSION_SIZE> m_firmwareVersion{}; ///< Terminated version string.
  uint16_t m_otaPort{};                                        ///< Port named in `OtaBeginReply`.
  uint32_t m_nextTag{1};                                       ///< Tag of the next queued request.
  std::optional<InFlight_t> m_inFlight;                        ///< In flight, or none.
  DispatcherSnapshot_t m_snapshot;                             ///< Counters.
};

} // namespace core
