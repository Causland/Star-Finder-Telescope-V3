/// @file
/// CommandDispatcher validates request shape, answers immediate requests, and turns queued
/// ones into intents whose results become responses.

#include "config_sample.hpp"
#include "core/axis_id.hpp"
#include "core/camera/camera_service.hpp"
#include "core/config/config.hpp"
#include "core/config/config_store.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/hw/camera_sensor.hpp"
#include "core/reject_reason.hpp"
#include "core/telemetry/telemetry.hpp"
#include "fakes/fake_settings_store.hpp"
#include "proto/command.pb.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <expected>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

using core::RejectReason;

namespace
{

/// A request with only `which_command` set.
///
/// @param[in] whichCommand the `starfinder_Request_*_tag`.
///
/// @return the request.
starfinder_Request request(pb_size_t whichCommand)
{
  starfinder_Request request = starfinder_Request_init_zero;
  request.which_command = whichCommand;
  return request;
}

/// A `TrajectoryAppend` request with `count` valid points 1 s apart.
///
/// @param[in] id the trajectory id.
/// @param[in] count the number of points.
///
/// @return the request.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; names say the meaning.
starfinder_Request append(uint32_t id, pb_size_t count)
{
  starfinder_Request req{request(starfinder_Request_trajectory_append_tag)};
  req.command.trajectory_append.trajectory_id = id;
  req.command.trajectory_append.points_count = count;
  uint64_t tUs{};
  for (starfinder_TrajectoryPoint& point :
       std::span{req.command.trajectory_append.points}.first(count))
  {
    tUs += 1'000'000;
    point = {.t_us = tUs, .az_deg = 10.0F, .el_deg = 45.0F};
  }
  return req;
}

/// A `ManualMove` go-to request.
///
/// @param[in] azDeg the azimuth angle, in degrees.
/// @param[in] elDeg the elevation angle, in degrees.
///
/// @return the request.
starfinder_Request manualGoTo(float azDeg, float elDeg)
{
  starfinder_Request req{request(starfinder_Request_manual_move_tag)};
  req.command.manual_move.which_move = starfinder_ManualMove_go_to_tag;
  req.command.manual_move.move.go_to = {.az_deg = azDeg, .el_deg = elDeg};
  return req;
}

/// A `ManualMove` rate request.
///
/// @param[in] azDps the azimuth rate, in °/s.
/// @param[in] elDps the elevation rate, in °/s.
///
/// @return the request.
starfinder_Request manualRate(float azDps, float elDps)
{
  starfinder_Request req{request(starfinder_Request_manual_move_tag)};
  req.command.manual_move.which_move = starfinder_ManualMove_rate_tag;
  req.command.manual_move.move.rate = {.az_deg_s = azDps, .el_deg_s = elDps};
  return req;
}

/// A `Focus` request.
///
/// @param[in] whichMove `starfinder_Focus_go_to_deg_tag` or `starfinder_Focus_jog_deg_tag`.
/// @param[in] deg the angle or change, in degrees.
///
/// @return the request.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; names say the meaning.
starfinder_Request focus(pb_size_t whichMove, float deg)
{
  starfinder_Request req{request(starfinder_Request_focus_tag)};
  req.command.focus.which_move = whichMove;
  if (whichMove == starfinder_Focus_go_to_deg_tag)
  {
    req.command.focus.move.go_to_deg = deg;
  }
  else
  {
    req.command.focus.move.jog_deg = deg;
  }
  return req;
}

/// A `ConfigSet` request carrying `config` (has_config set).
///
/// @param[in] config the partial config.
///
/// @return the request.
starfinder_Request configSet(const starfinder_Config& config)
{
  starfinder_Request req{request(starfinder_Request_config_set_tag)};
  req.command.config_set.has_config = true;
  req.command.config_set.config = config;
  return req;
}

/// A partial config setting one axis's `pid.kp`.
///
/// @param[in] axis the axis's index (`core::AZ` or `core::EL`).
/// @param[in] kp the gain.
///
/// @return the config.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; names say the meaning.
starfinder_Config kpConfig(std::size_t axis, double kp)
{
  starfinder_Config config starfinder_Config_init_zero;
  starfinder_AxisConfig& wire{axis == core::AZ ? config.az : config.el};
  (axis == core::AZ ? config.has_az : config.has_el) = true;
  wire.has_pid = true;
  wire.pid.has_kp = true;
  wire.pid.kp = kp;
  return config;
}

/// A camera control that records what it was asked and answers with scripted results.
class FakeCameraControl final : public core::CameraControl
{
public:
  core::RequestResult configure(const core::CameraSettings_t& settings,
                                core::CameraSettings_t& applied,
                                core::CameraLimits_t& limits) override
  {
    requested = settings;
    if (refusal)
    {
      return std::unexpected{*refusal};
    }
    applied = {.autoExposure = settings.autoExposure, .exposureUs = 9'000, .gain = 2.5F};
    limits = {.exposureMinUs = 100, .exposureMaxUs = 40'000, .gainMax = 8.0F};
    return {};
  }

  core::RequestResult liveView(bool enabled, float rateHz) override
  {
    liveEnabled = enabled;
    liveRate = rateHz;
    if (refusal)
    {
      return std::unexpected{*refusal};
    }
    return {};
  }

  std::expected<uint32_t, RejectReason> capture(uint64_t nowUs) override
  {
    captureAtUs = nowUs;
    if (refusal)
    {
      return std::unexpected{*refusal};
    }
    return 77U;
  }

  [[nodiscard]] uint16_t capturePort() const override { return 8006; }

  std::optional<RejectReason> refusal; ///< Refuse every request with this.
  core::CameraSettings_t requested;    ///< Last `configure` settings.
  bool liveEnabled{};                  ///< Last `liveView` enabled.
  float liveRate{};                    ///< Last `liveView` rate.
  uint64_t captureAtUs{};              ///< Last `capture` time.
};

/// A dispatcher and helpers that read its outcomes without unchecked access.
class CommandDispatcherTest : public ::testing::Test
{
protected:
  /// Handle a request expected to be answered at once.
  ///
  /// @param[in] nowUs the current time, in µs.
  /// @param[in] req the request.
  ///
  /// @return the response, or none when `handle` returned an intent.
  std::optional<starfinder_Response> immediate(uint64_t nowUs, const starfinder_Request& req)
  {
    const core::DispatchOutcome outcome{m_dispatcher.handle(nowUs, req)};
    const auto* response{std::get_if<starfinder_Response>(&outcome)};
    return response != nullptr ? std::optional<starfinder_Response>{*response} : std::nullopt;
  }

  /// Handle a request expected to be queued.
  ///
  /// @param[in] nowUs the current time, in µs.
  /// @param[in] req the request.
  ///
  /// @return the intent, or none when `handle` returned a response.
  std::optional<core::Intent_t> queued(uint64_t nowUs, const starfinder_Request& req)
  {
    const core::DispatchOutcome outcome{m_dispatcher.handle(nowUs, req)};
    const auto* intent{std::get_if<core::Intent_t>(&outcome)};
    return intent != nullptr ? std::optional<core::Intent_t>{*intent} : std::nullopt;
  }

  /// Queue a request and complete it with a result.
  ///
  /// @param[in] req a request that becomes an intent.
  /// @param[in] result the scripted result.
  /// @param[in] tickUs the deciding tick's time, in µs.
  ///
  /// @return the response, or none when the request was not queued or not completed.
  std::optional<starfinder_Response> roundTrip(const starfinder_Request& req,
                                               core::RequestResult result, uint64_t tickUs)
  {
    const std::optional<core::Intent_t> intent{queued(tickUs - 10, req)};
    if (!intent)
    {
      return std::nullopt;
    }
    return m_dispatcher.complete({.tag = intent->tag, .result = result, .nowUs = tickUs});
  }

  /// `pid.kp` of an axis in the store's current config.
  ///
  /// @param[in] axis the axis's index.
  ///
  /// @return the gain.
  [[nodiscard]] double currentKp(std::size_t axis) const
  {
    return m_config.current().control.axes.at(axis).pid.kP;
  }

  core::Telemetry m_telemetry{"v", 10.0F};                     ///< Owner of the telemetry rate.
  test::FakeSettingsStore m_settings;                          ///< Config storage.
  core::ConfigStore m_config{test::validConfig(), m_settings}; ///< The config store.
  FakeCameraControl m_camera;                                  ///< The camera.
  core::CommandDispatcher m_dispatcher{"v1.2.3-4-gabcdef", m_telemetry, m_config,
                                       &m_camera}; ///< Under test, with a camera.
  core::CommandDispatcher m_noCamera{"v", m_telemetry, m_config, nullptr}; ///< Without a camera.
};

/// The `which_result` of a response, or 0 for none.
///
/// @param[in] response a response, or none.
///
/// @return the result tag.
pb_size_t resultOf(const std::optional<starfinder_Response>& response)
{
  return response ? response->which_result : 0;
}

/// The rejection reason and detail of a response, or none when it is not a rejection.
///
/// @param[in] response a response, or none.
///
/// @return the reason and detail.
std::optional<std::pair<starfinder_RejectReason, std::string_view>>
rejectionOf(const std::optional<starfinder_Response>& response)
{
  if (!response || response->which_result != starfinder_Response_rejected_tag)
  {
    return std::nullopt;
  }
  return std::pair<starfinder_RejectReason, std::string_view>{
      response->result.rejected.reason, std::string_view{response->result.rejected.detail}};
}

/// The rejection reason of a response, or `UNSPECIFIED` when it is not a rejection.
///
/// @param[in] response a response, or none.
///
/// @return the reason.
starfinder_RejectReason reasonOf(const std::optional<starfinder_Response>& response)
{
  const auto rejection{rejectionOf(response)};
  return rejection ? rejection->first : starfinder_RejectReason_REJECT_REASON_UNSPECIFIED;
}

/// The telescope time of a response, or 0 for none.
///
/// @param[in] response a response, or none.
///
/// @return the time, in µs.
uint64_t timeOf(const std::optional<starfinder_Response>& response)
{
  return response ? response->telescope_time_us : 0;
}

// ----- Task 1: reject-reason mapping -------------------------------------------------------

TEST_F(CommandDispatcherTest, EveryCoreReasonMapsToTheWireReasonOfTheSameName)
{
  const std::array<std::pair<RejectReason, starfinder_RejectReason>, 14> cases{{
      {RejectReason::WRONG_MODE, starfinder_RejectReason_REJECT_REASON_WRONG_MODE},
      {RejectReason::TRAJECTORY_EMPTY, starfinder_RejectReason_REJECT_REASON_TRAJECTORY_EMPTY},
      {RejectReason::ABORT_TRAJECTORY_FIRST,
       starfinder_RejectReason_REJECT_REASON_ABORT_TRAJECTORY_FIRST},
      {RejectReason::STOP_MOTION_FIRST, starfinder_RejectReason_REJECT_REASON_STOP_MOTION_FIRST},
      {RejectReason::CLEAR_FAULT_FIRST, starfinder_RejectReason_REJECT_REASON_CLEAR_FAULT_FIRST},
      {RejectReason::NOT_IN_FAULT, starfinder_RejectReason_REJECT_REASON_NOT_IN_FAULT},
      {RejectReason::FAULT_ACTIVE, starfinder_RejectReason_REJECT_REASON_FAULT_ACTIVE},
      {RejectReason::AXES_MOVING, starfinder_RejectReason_REJECT_REASON_AXES_MOVING},
      {RejectReason::POINT_IN_PAST, starfinder_RejectReason_REJECT_REASON_POINT_IN_PAST},
      {RejectReason::OUT_OF_ORDER, starfinder_RejectReason_REJECT_REASON_OUT_OF_ORDER},
      {RejectReason::BUFFER_FULL, starfinder_RejectReason_REJECT_REASON_BUFFER_FULL},
      {RejectReason::ID_MISMATCH, starfinder_RejectReason_REJECT_REASON_ID_MISMATCH},
      {RejectReason::CAMERA_BUSY, starfinder_RejectReason_REJECT_REASON_CAMERA_BUSY},
      {RejectReason::OUT_OF_RANGE, starfinder_RejectReason_REJECT_REASON_OUT_OF_RANGE},
  }};
  for (const auto& [core, wire] : cases)
  {
    const auto rejection{rejectionOf(
        roundTrip(request(starfinder_Request_trajectory_start_tag), std::unexpected{core}, 1000))};
    EXPECT_EQ(rejection, (std::pair<starfinder_RejectReason, std::string_view>{wire, ""}))
        << "core reason " << static_cast<int>(core);
  }
}

TEST_F(CommandDispatcherTest, AcceptedResultIsAccepted)
{
  EXPECT_EQ(resultOf(roundTrip(request(starfinder_Request_trajectory_start_tag), {}, 1000)),
            starfinder_Response_accepted_tag);
}

TEST_F(CommandDispatcherTest, HelloFirstRejectsAndCounts)
{
  core::CommandDispatcher dispatcher{"v", m_telemetry, m_config, nullptr};
  // cppcheck-suppress ignoredReturnValue ; false positive: it initializes `response`.
  const starfinder_Response response{dispatcher.helloFirst(42)};
  EXPECT_EQ(response.which_result, starfinder_Response_rejected_tag);
  EXPECT_EQ(response.result.rejected.reason, starfinder_RejectReason_REJECT_REASON_HELLO_FIRST);
  EXPECT_EQ(response.telescope_time_us, 42U);
  EXPECT_EQ(dispatcher.snapshot().requests, 1U);
  EXPECT_EQ(dispatcher.snapshot().rejected, 1U);
  EXPECT_FALSE(dispatcher.inFlight());
}

// ----- Task 2: immediate path ---------------------------------------------------------------

TEST_F(CommandDispatcherTest, HelloRepliesWithVersions)
{
  starfinder_Request req{request(starfinder_Request_hello_tag)};
  req.command.hello.protocol_version = 1;

  const std::optional<starfinder_Response> response{immediate(500, req)};

  EXPECT_EQ(timeOf(response), 500U);
  ASSERT_EQ(resultOf(response), starfinder_Response_hello_tag);
  const starfinder_HelloReply hello{response.value_or(starfinder_Response{}).result.hello};
  EXPECT_EQ(hello.protocol_version, starfinder_ProtocolVersion_PROTOCOL_VERSION_CURRENT);
  EXPECT_STREQ(hello.firmware_version, "v1.2.3-4-gabcdef");
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, HelloFromAnUnknownVersionIsStillAnswered)
{
  starfinder_Request req{request(starfinder_Request_hello_tag)};
  req.command.hello.protocol_version = 99;

  EXPECT_EQ(resultOf(immediate(500, req)), starfinder_Response_hello_tag);
}

TEST_F(CommandDispatcherTest, PingIsAcceptedWithTheDispatchersTime)
{
  const std::optional<starfinder_Response> response{
      immediate(700, request(starfinder_Request_ping_tag))};

  EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag);
  EXPECT_EQ(timeOf(response), 700U);
}

TEST_F(CommandDispatcherTest, SetTelemetryRateIsAcceptedAtOnce)
{
  starfinder_Request req{request(starfinder_Request_set_telemetry_rate_tag)};
  req.command.set_telemetry_rate.rate_hz = 20.0F;

  const std::optional<starfinder_Response> response{immediate(700, req)};

  EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag);
  EXPECT_EQ(timeOf(response), 700U);
  EXPECT_FLOAT_EQ(m_telemetry.rateHz(), 20.0F);
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, SetTelemetryRateOutOfRangeNamesTheField)
{
  starfinder_Request req{request(starfinder_Request_set_telemetry_rate_tag)};
  req.command.set_telemetry_rate.rate_hz = 0.0F;

  EXPECT_EQ(rejectionOf(immediate(700, req)),
            (std::pair<starfinder_RejectReason, std::string_view>{
                starfinder_RejectReason_REJECT_REASON_INVALID, "rate_hz"}));
  EXPECT_FLOAT_EQ(m_telemetry.rateHz(), 10.0F);
}

TEST_F(CommandDispatcherTest, EmptyCommandIsInvalid)
{
  EXPECT_EQ(rejectionOf(immediate(700, request(0))),
            (std::pair<starfinder_RejectReason, std::string_view>{
                starfinder_RejectReason_REJECT_REASON_INVALID, "command"}));
}

TEST_F(CommandDispatcherTest, WithoutCameraLiveViewIsUnsupported)
{
  const std::array<std::pair<pb_size_t, std::string_view>, 3> cases{{
      {starfinder_Request_live_view_tag, "live_view"},
      {starfinder_Request_capture_tag, "capture"},
      {starfinder_Request_camera_config_tag, "camera_config"},
  }};
  for (const auto& [which, name] : cases)
  {
    const core::DispatchOutcome outcome{m_noCamera.handle(700, request(which))};
    const auto* response{std::get_if<starfinder_Response>(&outcome)};
    ASSERT_NE(response, nullptr) << name;
    EXPECT_EQ(rejectionOf(*response),
              (std::pair<starfinder_RejectReason, std::string_view>{
                  starfinder_RejectReason_REJECT_REASON_UNSUPPORTED, name}));
    EXPECT_FALSE(m_noCamera.inFlight()) << name;
  }
}

TEST_F(CommandDispatcherTest, LiveViewGoesToCamera)
{
  starfinder_Request req{request(starfinder_Request_live_view_tag)};
  req.command.live_view = {.enabled = true, .rate_hz = 4.0F};

  EXPECT_EQ(resultOf(immediate(700, req)), starfinder_Response_accepted_tag);
  EXPECT_TRUE(m_camera.liveEnabled);
  EXPECT_FLOAT_EQ(m_camera.liveRate, 4.0F);
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, CaptureReplyCarriesIdAndPort)
{
  const auto response{immediate(900, request(starfinder_Request_capture_tag))};

  ASSERT_EQ(resultOf(response), starfinder_Response_capture_tag);
  EXPECT_EQ(response->result.capture.capture_id, 77U);
  EXPECT_EQ(response->result.capture.port, 8006U);
  EXPECT_EQ(m_camera.captureAtUs, 900U);
  EXPECT_EQ(timeOf(response), 900U);
}

TEST_F(CommandDispatcherTest, CameraConfigReplyCarriesAppliedAndLimits)
{
  starfinder_Request req{request(starfinder_Request_camera_config_tag)};
  req.command.camera_config = {.auto_exposure = false, .exposure_us = 5'000, .gain = 3.0F};

  const auto response{immediate(700, req)};

  ASSERT_EQ(resultOf(response), starfinder_Response_camera_config_tag);
  EXPECT_FALSE(m_camera.requested.autoExposure);
  EXPECT_EQ(m_camera.requested.exposureUs, 5'000U);
  EXPECT_FLOAT_EQ(m_camera.requested.gain, 3.0F);
  const starfinder_CameraConfigReply& reply{response->result.camera_config};
  EXPECT_FALSE(reply.auto_exposure);
  EXPECT_EQ(reply.exposure_us, 9'000U);
  EXPECT_FLOAT_EQ(reply.gain, 2.5F);
  EXPECT_EQ(reply.exposure_min_us, 100U);
  EXPECT_EQ(reply.exposure_max_us, 40'000U);
  EXPECT_FLOAT_EQ(reply.gain_max, 8.0F);
}

TEST_F(CommandDispatcherTest, CameraRefusalIsRejected)
{
  m_camera.refusal = RejectReason::CAMERA_BUSY;
  EXPECT_EQ(reasonOf(immediate(700, request(starfinder_Request_capture_tag))),
            starfinder_RejectReason_REJECT_REASON_CAMERA_BUSY);
  EXPECT_EQ(reasonOf(immediate(700, request(starfinder_Request_camera_config_tag))),
            starfinder_RejectReason_REJECT_REASON_CAMERA_BUSY);

  m_camera.refusal = RejectReason::WRONG_MODE;
  EXPECT_EQ(reasonOf(immediate(700, request(starfinder_Request_live_view_tag))),
            starfinder_RejectReason_REJECT_REASON_WRONG_MODE);
  EXPECT_EQ(m_dispatcher.snapshot().rejected, 3U);
}

TEST_F(CommandDispatcherTest, OutOfRangeLiveViewNamesTheRate)
{
  m_camera.refusal = RejectReason::OUT_OF_RANGE;
  starfinder_Request req{request(starfinder_Request_live_view_tag)};
  req.command.live_view = {.enabled = true, .rate_hz = 50.0F};

  EXPECT_EQ(rejectionOf(immediate(700, req)),
            (std::pair<starfinder_RejectReason, std::string_view>{
                starfinder_RejectReason_REJECT_REASON_OUT_OF_RANGE, "rate_hz"}));
}

TEST_F(CommandDispatcherTest, OutOfRangeCameraConfigNamesTheGain)
{
  m_camera.refusal = RejectReason::OUT_OF_RANGE;

  EXPECT_EQ(rejectionOf(immediate(700, request(starfinder_Request_camera_config_tag))),
            (std::pair<starfinder_RejectReason, std::string_view>{
                starfinder_RejectReason_REJECT_REASON_OUT_OF_RANGE, "gain"}));
}

TEST_F(CommandDispatcherTest, UnknownCommandIsUnsupportedWithoutAName)
{
  // A newer ground station may send a request this firmware's proto does not know.
  EXPECT_EQ(rejectionOf(immediate(700, request(starfinder_Request_camera_config_tag + 1))),
            (std::pair<starfinder_RejectReason, std::string_view>{
                starfinder_RejectReason_REJECT_REASON_UNSUPPORTED, ""}));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, CountersCountRequestsAndRejections)
{
  (void)immediate(700, request(starfinder_Request_ping_tag));
  m_camera.refusal = RejectReason::WRONG_MODE;
  (void)immediate(700, request(starfinder_Request_live_view_tag));
  (void)immediate(700, request(0));

  const core::DispatcherSnapshot_t snapshot{m_dispatcher.snapshot()};
  EXPECT_EQ(snapshot.requests, 3U);
  EXPECT_EQ(snapshot.rejected, 2U);
}

TEST(CommandDispatcherStandaloneTest, LongFirmwareVersionIsTruncated)
{
  core::Telemetry telemetry{"v", 10.0F};
  test::FakeSettingsStore settings;
  core::ConfigStore config{test::validConfig(), settings};
  core::CommandDispatcher dispatcher{std::string(60, 'x'), telemetry, config, nullptr};
  const core::DispatchOutcome outcome{
      dispatcher.handle(500, request(starfinder_Request_hello_tag))};
  const auto* response{std::get_if<starfinder_Response>(&outcome)};

  ASSERT_NE(response, nullptr);
  EXPECT_EQ(std::strlen(response->result.hello.firmware_version), 47U);
}

// ----- Task 3: shape validation -------------------------------------------------------------

/// An `invalid` rejection with a detail.
///
/// @param[in] field the field name.
///
/// @return the expected reason and detail.
std::pair<starfinder_RejectReason, std::string_view> invalidField(std::string_view field)
{
  return {starfinder_RejectReason_REJECT_REASON_INVALID, field};
}

TEST_F(CommandDispatcherTest, EmptyAppendIsInvalid)
{
  EXPECT_EQ(rejectionOf(immediate(700, append(7, 0))), invalidField("points"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, AppendWithMorePointsThanTheWireHoldsIsInvalid)
{
  starfinder_Request req{append(7, 1)};
  req.command.trajectory_append.points_count = std::size(req.command.trajectory_append.points) + 1;

  EXPECT_EQ(rejectionOf(immediate(700, req)), invalidField("points"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, NonFiniteAzInAnyPointIsInvalid)
{
  starfinder_Request req{append(7, 3)};
  req.command.trajectory_append.points[2].az_deg = NAN;

  EXPECT_EQ(rejectionOf(immediate(700, req)), invalidField("points.az_deg"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, NonFiniteElInAnyPointIsInvalid)
{
  starfinder_Request req{append(7, 2)};
  req.command.trajectory_append.points[0].el_deg = INFINITY;

  EXPECT_EQ(rejectionOf(immediate(700, req)), invalidField("points.el_deg"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, AzIsCheckedBeforeElAcrossAllPoints)
{
  starfinder_Request req{append(7, 3)};
  req.command.trajectory_append.points[0].el_deg = NAN;
  req.command.trajectory_append.points[2].az_deg = NAN;

  EXPECT_EQ(rejectionOf(immediate(700, req)), invalidField("points.az_deg"));
}

TEST_F(CommandDispatcherTest, ManualMoveWithoutAVariantIsInvalid)
{
  EXPECT_EQ(rejectionOf(immediate(700, request(starfinder_Request_manual_move_tag))),
            invalidField("move"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, NonFiniteManualGoToIsInvalid)
{
  EXPECT_EQ(rejectionOf(immediate(700, manualGoTo(NAN, 40.0F))), invalidField("go_to.az_deg"));
  EXPECT_EQ(rejectionOf(immediate(700, manualGoTo(30.0F, -INFINITY))),
            invalidField("go_to.el_deg"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, NonFiniteManualRateIsInvalid)
{
  EXPECT_EQ(rejectionOf(immediate(700, manualRate(NAN, 1.0F))), invalidField("rate.az_deg_s"));
  EXPECT_EQ(rejectionOf(immediate(700, manualRate(1.0F, INFINITY))), invalidField("rate.el_deg_s"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, FocusWithoutAVariantIsInvalid)
{
  EXPECT_EQ(rejectionOf(immediate(700, request(starfinder_Request_focus_tag))),
            invalidField("move"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, NonFiniteFocusIsInvalid)
{
  EXPECT_EQ(rejectionOf(immediate(700, focus(starfinder_Focus_go_to_deg_tag, NAN))),
            invalidField("go_to_deg"));
  EXPECT_EQ(rejectionOf(immediate(700, focus(starfinder_Focus_jog_deg_tag, INFINITY))),
            invalidField("jog_deg"));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, OutOfOrderPointsAreNotAShapeError)
{
  starfinder_Request req{append(7, 2)};
  req.command.trajectory_append.points[1].t_us = req.command.trajectory_append.points[0].t_us;

  EXPECT_TRUE(queued(700, req));
}

// ----- Task 4: queued path ------------------------------------------------------------------

/// The body of an intent, or none.
///
/// @param[in] intent an intent, or none.
///
/// @return the body, or none.
std::optional<core::IntentBody> bodyOf(const std::optional<core::Intent_t>& intent)
{
  return intent ? std::optional<core::IntentBody>{intent->body} : std::nullopt;
}

/// An intent body's alternative, or none when it holds another one.
///
/// @param[in] body an intent body, or none.
///
/// @return the alternative, or none.
template <typename T>
std::optional<T> as(const std::optional<core::IntentBody>& body)
{
  const T* value{body ? std::get_if<T>(&*body) : nullptr};
  return value != nullptr ? std::optional<T>{*value} : std::nullopt;
}

TEST_F(CommandDispatcherTest, AppendBecomesAnIntentWithDoublePoints)
{
  starfinder_Request req{append(7, 2)};
  req.command.trajectory_append.points[0] = {.t_us = 1'000'000, .az_deg = 10.5F, .el_deg = 45.25F};
  req.command.trajectory_append.points[1] = {.t_us = 2'000'000, .az_deg = 11.0F, .el_deg = 45.5F};

  const auto intent{as<core::TrajectoryAppendIntent_t>(bodyOf(queued(700, req)))};

  ASSERT_TRUE(intent);
  const core::TrajectoryAppendIntent_t body{intent.value_or(core::TrajectoryAppendIntent_t{})};
  EXPECT_EQ(body.id, 7U);
  EXPECT_EQ(body.count, 2U);
  EXPECT_EQ(body.points[0].azDeg, 10.5);
  EXPECT_EQ(body.points[0].elDeg, 45.25);
  EXPECT_EQ(body.points[1].tUs, 2'000'000U);
  EXPECT_EQ(body.points[1].azDeg, 11.0);
  EXPECT_EQ(body.points[1].elDeg, 45.5);
  EXPECT_TRUE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, StartAbortAndClearFaultBecomeTheirIntents)
{
  const std::array<std::pair<pb_size_t, std::size_t>, 3> cases{{
      {starfinder_Request_trajectory_start_tag,
       core::IntentBody{core::StartTrajectoryIntent_t{}}.index()},
      {starfinder_Request_trajectory_abort_tag,
       core::IntentBody{core::AbortTrajectoryIntent_t{}}.index()},
      {starfinder_Request_clear_fault_tag, core::IntentBody{core::ClearFaultIntent_t{}}.index()},
  }};
  for (const auto& [which, index] : cases)
  {
    const std::optional<core::IntentBody> body{bodyOf(queued(700, request(which)))};
    (void)m_dispatcher.busy(701);
    ASSERT_TRUE(body) << which;
    EXPECT_EQ(body.value_or(core::IntentBody{}).index(), index) << which;
  }
}

TEST_F(CommandDispatcherTest, ManualGoToAndRateBecomeManualMoves)
{
  const auto goTo{as<core::ManualMoveIntent_t>(bodyOf(queued(700, manualGoTo(30.0F, 40.0F))))};
  (void)m_dispatcher.busy(701);
  const auto rate{as<core::ManualMoveIntent_t>(bodyOf(queued(700, manualRate(1.5F, -2.0F))))};

  ASSERT_TRUE(goTo);
  ASSERT_TRUE(rate);
  const core::ManualTarget goToTarget{goTo.value_or(core::ManualMoveIntent_t{}).target};
  const core::ManualTarget rateTarget{rate.value_or(core::ManualMoveIntent_t{}).target};
  const auto* angles{std::get_if<core::AzEl_t>(&goToTarget)};
  const auto* rates{std::get_if<core::AzElRate_t>(&rateTarget)};
  ASSERT_NE(angles, nullptr);
  ASSERT_NE(rates, nullptr);
  EXPECT_EQ(angles->azDeg, 30.0);
  EXPECT_EQ(angles->elDeg, 40.0);
  EXPECT_EQ(rates->azDps, 1.5);
  EXPECT_EQ(rates->elDps, -2.0);
}

TEST_F(CommandDispatcherTest, ManualStopBecomesStopManual)
{
  starfinder_Request req{request(starfinder_Request_manual_move_tag)};
  req.command.manual_move.which_move = starfinder_ManualMove_stop_tag;

  EXPECT_TRUE(as<core::StopManualIntent_t>(bodyOf(queued(700, req))));
}

TEST_F(CommandDispatcherTest, FocusGoToAndJogBecomeFocusMoves)
{
  const auto goTo{
      as<core::FocusIntent_t>(bodyOf(queued(700, focus(starfinder_Focus_go_to_deg_tag, 90.0F))))};
  (void)m_dispatcher.busy(701);
  const auto jog{
      as<core::FocusIntent_t>(bodyOf(queued(700, focus(starfinder_Focus_jog_deg_tag, -15.0F))))};

  ASSERT_TRUE(goTo);
  ASSERT_TRUE(jog);
  const core::FocusMove_t goToMove{goTo.value_or(core::FocusIntent_t{}).move};
  const core::FocusMove_t jogMove{jog.value_or(core::FocusIntent_t{}).move};
  EXPECT_EQ(goToMove.kind, core::FocusMoveKind::GO_TO);
  EXPECT_EQ(goToMove.deg, 90.0);
  EXPECT_EQ(jogMove.kind, core::FocusMoveKind::JOG);
  EXPECT_EQ(jogMove.deg, -15.0);
}

TEST_F(CommandDispatcherTest, TagsIncreaseAcrossRequests)
{
  const auto first{queued(700, request(starfinder_Request_trajectory_start_tag))};
  ASSERT_TRUE(first);
  const uint32_t firstTag{first.value_or(core::Intent_t{}).tag};
  (void)m_dispatcher.complete({.tag = firstTag, .result = {}, .nowUs = 710});
  const auto second{queued(800, request(starfinder_Request_trajectory_abort_tag))};

  ASSERT_TRUE(second);
  EXPECT_EQ(second.value_or(core::Intent_t{}).tag, firstTag + 1);
}

TEST_F(CommandDispatcherTest, QueuedResponseCarriesTheTicksTime)
{
  const auto intent{queued(1000, request(starfinder_Request_trajectory_start_tag))};
  ASSERT_TRUE(intent);

  const std::optional<starfinder_Response> response{m_dispatcher.complete(
      {.tag = intent.value_or(core::Intent_t{}).tag, .result = {}, .nowUs = 1010})};

  EXPECT_EQ(timeOf(response), 1010U);
  EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag);
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, OwnerRefusalPassesThrough)
{
  const auto intent{queued(1000, request(starfinder_Request_trajectory_start_tag))};
  ASSERT_TRUE(intent);

  const std::optional<starfinder_Response> response{
      m_dispatcher.complete({.tag = intent.value_or(core::Intent_t{}).tag,
                             .result = std::unexpected{RejectReason::ABORT_TRAJECTORY_FIRST},
                             .nowUs = 1010})};

  EXPECT_EQ(rejectionOf(response),
            (std::pair<starfinder_RejectReason, std::string_view>{
                starfinder_RejectReason_REJECT_REASON_ABORT_TRAJECTORY_FIRST, ""}));
  EXPECT_EQ(m_dispatcher.snapshot().rejected, 1U);
}

TEST_F(CommandDispatcherTest, ForeignTagIsIgnored)
{
  const auto intent{queued(1000, request(starfinder_Request_trajectory_start_tag))};
  ASSERT_TRUE(intent);
  const uint32_t tag{intent.value_or(core::Intent_t{}).tag};

  EXPECT_FALSE(m_dispatcher.complete({.tag = tag + 1, .result = {}, .nowUs = 1010}));
  EXPECT_TRUE(m_dispatcher.inFlight());
  EXPECT_EQ(resultOf(m_dispatcher.complete({.tag = tag, .result = {}, .nowUs = 1020})),
            starfinder_Response_accepted_tag);
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, BusyRejectsTheInFlightRequest)
{
  const auto intent{queued(1000, request(starfinder_Request_trajectory_start_tag))};
  ASSERT_TRUE(intent);

  const starfinder_Response response{m_dispatcher.busy(1001)};

  EXPECT_EQ(rejectionOf(response), (std::pair<starfinder_RejectReason, std::string_view>{
                                       starfinder_RejectReason_REJECT_REASON_BUSY, ""}));
  EXPECT_EQ(timeOf(response), 1001U);
  EXPECT_FALSE(m_dispatcher.inFlight());
  EXPECT_EQ(m_dispatcher.snapshot().rejected, 1U);
  EXPECT_FALSE(m_dispatcher.complete(
      {.tag = intent.value_or(core::Intent_t{}).tag, .result = {}, .nowUs = 1010}));
}

TEST_F(CommandDispatcherTest, InFlightOnlyBetweenHandleAndComplete)
{
  EXPECT_FALSE(m_dispatcher.inFlight());
  const auto intent{queued(1000, request(starfinder_Request_trajectory_start_tag))};
  ASSERT_TRUE(intent);
  EXPECT_TRUE(m_dispatcher.inFlight());

  const std::optional<starfinder_Response> first{m_dispatcher.complete(
      {.tag = intent.value_or(core::Intent_t{}).tag, .result = {}, .nowUs = 1010})};
  EXPECT_FALSE(m_dispatcher.inFlight());
  const std::optional<starfinder_Response> second{
      immediate(1020, request(starfinder_Request_ping_tag))};

  EXPECT_EQ(timeOf(first), 1010U);
  EXPECT_EQ(timeOf(second), 1020U);
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, CountersCountQueuedAndBusyRequests)
{
  const auto start{queued(1000, request(starfinder_Request_trajectory_start_tag))};
  ASSERT_TRUE(start);
  (void)m_dispatcher.complete(
      {.tag = start.value_or(core::Intent_t{}).tag, .result = {}, .nowUs = 1010});
  ASSERT_TRUE(queued(1020, request(starfinder_Request_trajectory_abort_tag)));
  (void)m_dispatcher.busy(1021);

  const core::DispatcherSnapshot_t snapshot{m_dispatcher.snapshot()};
  EXPECT_EQ(snapshot.requests, 2U);
  EXPECT_EQ(snapshot.rejected, 1U);
}

TEST_F(CommandDispatcherTest, SecondCompleteWithTheSameTagIsIgnored)
{
  const auto intent{queued(1000, request(starfinder_Request_trajectory_start_tag))};
  ASSERT_TRUE(intent);
  const uint32_t tag{intent.value_or(core::Intent_t{}).tag};

  EXPECT_TRUE(m_dispatcher.complete({.tag = tag, .result = {}, .nowUs = 1010}));
  EXPECT_FALSE(m_dispatcher.complete(
      {.tag = tag, .result = std::unexpected{RejectReason::WRONG_MODE}, .nowUs = 1020}));
  EXPECT_FALSE(m_dispatcher.inFlight());
  EXPECT_EQ(m_dispatcher.snapshot().rejected, 0U);
}

// --- Configuration ---

TEST_F(CommandDispatcherTest, ConfigGetReturnsTheWholeConfigAtOnce)
{
  const std::optional<starfinder_Response> response{
      immediate(700, request(starfinder_Request_config_get_tag))};
  ASSERT_EQ(resultOf(response), starfinder_Response_config_get_tag);
  const starfinder_ConfigGetReply reply{response ? response->result.config_get
                                                 : starfinder_ConfigGetReply{}};
  EXPECT_TRUE(reply.has_config);
  EXPECT_DOUBLE_EQ(reply.config.az.pid.kp, 0.01);
  EXPECT_TRUE(reply.config.network.has_telemetry_rate_hz);
  EXPECT_EQ(timeOf(response), 700U);
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, ConfigSetBecomesAnApplyIntent)
{
  const std::optional<core::Intent_t> intent{queued(700, configSet(kpConfig(core::EL, 0.02)))};
  const auto* apply{intent ? std::get_if<core::ApplyConfigIntent_t>(&intent->body) : nullptr};
  ASSERT_NE(apply, nullptr);
  EXPECT_DOUBLE_EQ(apply->config.axes.at(core::EL).pid.kP, 0.02);
  EXPECT_DOUBLE_EQ(currentKp(core::EL), 0.01);
  EXPECT_TRUE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, ConfigSetOutOfBoundsNamesTheField)
{
  EXPECT_EQ(rejectionOf(immediate(700, configSet(kpConfig(core::AZ, 2.0)))),
            (std::pair<starfinder_RejectReason, std::string_view>{
                starfinder_RejectReason_REJECT_REASON_CONFIG_INVALID, "az.pid.kp"}));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, ConfigSetWithoutAConfigIsInvalid)
{
  EXPECT_EQ(rejectionOf(immediate(700, request(starfinder_Request_config_set_tag))),
            (std::pair<starfinder_RejectReason, std::string_view>{
                starfinder_RejectReason_REJECT_REASON_CONFIG_INVALID, "config"}));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, CompleteCommitsWhatTheTickApplied)
{
  // Also what happens when the connection drops after submit: the caller still completes.
  const std::optional<starfinder_Response> response{
      roundTrip(configSet(kpConfig(core::AZ, 0.02)), {}, 900)};
  ASSERT_EQ(resultOf(response), starfinder_Response_config_set_tag);
  EXPECT_FALSE(response ? response->result.config_set.reboot_required : true);
  EXPECT_EQ(timeOf(response), 900U);
  EXPECT_DOUBLE_EQ(currentKp(core::AZ), 0.02);
  EXPECT_TRUE(m_config.snapshot().unsaved);
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, RebootValueIsReported)
{
  starfinder_Config reversed starfinder_Config_init_zero;
  reversed.has_az = true;
  reversed.az.has_reversed = true;
  reversed.az.reversed = true;
  const std::optional<starfinder_Response> response{roundTrip(configSet(reversed), {}, 900)};
  ASSERT_EQ(resultOf(response), starfinder_Response_config_set_tag);
  EXPECT_TRUE(response ? response->result.config_set.reboot_required : false);
}

TEST_F(CommandDispatcherTest, BusyDiscardsTheStagedConfig)
{
  ASSERT_TRUE(queued(700, configSet(kpConfig(core::AZ, 0.02))));
  EXPECT_EQ(reasonOf(m_dispatcher.busy(710)), starfinder_RejectReason_REJECT_REASON_BUSY);
  EXPECT_DOUBLE_EQ(currentKp(core::AZ), 0.01);

  // The next change stages from the unchanged config, not from the discarded one.
  const std::optional<core::Intent_t> intent{queued(720, configSet(kpConfig(core::EL, 0.03)))};
  const auto* apply{intent ? std::get_if<core::ApplyConfigIntent_t>(&intent->body) : nullptr};
  ASSERT_NE(apply, nullptr);
  EXPECT_DOUBLE_EQ(apply->config.axes.at(core::AZ).pid.kP, 0.01);
  EXPECT_DOUBLE_EQ(apply->config.axes.at(core::EL).pid.kP, 0.03);
}

TEST_F(CommandDispatcherTest, RefusedApplyKeepsTheConfig)
{
  const std::optional<starfinder_Response> response{roundTrip(
      configSet(kpConfig(core::AZ, 0.02)), std::unexpected{RejectReason::WRONG_MODE}, 900)};
  EXPECT_EQ(reasonOf(response), starfinder_RejectReason_REJECT_REASON_WRONG_MODE);
  EXPECT_DOUBLE_EQ(currentKp(core::AZ), 0.01);
  EXPECT_FALSE(m_config.snapshot().unsaved);
}

TEST_F(CommandDispatcherTest, ConfigResetAppliesTheDefaults)
{
  ASSERT_EQ(resultOf(roundTrip(configSet(kpConfig(core::AZ, 0.02)), {}, 900)),
            starfinder_Response_config_set_tag);

  const std::optional<core::Intent_t> intent{
      queued(1000, request(starfinder_Request_config_reset_tag))};
  const auto* apply{intent ? std::get_if<core::ApplyConfigIntent_t>(&intent->body) : nullptr};
  ASSERT_NE(apply, nullptr);
  EXPECT_DOUBLE_EQ(apply->config.axes.at(core::AZ).pid.kP, 0.01);
  const std::optional<starfinder_Response> response{m_dispatcher.complete(
      {.tag = intent.value_or(core::Intent_t{}).tag, .result = {}, .nowUs = 1010})};
  EXPECT_EQ(resultOf(response), starfinder_Response_config_set_tag);
  EXPECT_DOUBLE_EQ(currentKp(core::AZ), 0.01);
}

TEST_F(CommandDispatcherTest, ConfigSaveIsGatedThenWrites)
{
  ASSERT_EQ(resultOf(roundTrip(configSet(kpConfig(core::AZ, 0.02)), {}, 900)),
            starfinder_Response_config_set_tag);
  const std::optional<core::Intent_t> intent{
      queued(1000, request(starfinder_Request_config_save_tag))};
  ASSERT_TRUE(intent && std::holds_alternative<core::SaveConfigIntent_t>(intent->body));
  EXPECT_EQ(m_settings.saveCount(), 0);

  const std::optional<starfinder_Response> response{m_dispatcher.complete(
      {.tag = intent.value_or(core::Intent_t{}).tag, .result = {}, .nowUs = 1010})};
  EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag);
  EXPECT_EQ(m_settings.saveCount(), 1);
  EXPECT_FALSE(m_config.snapshot().unsaved);
}

TEST_F(CommandDispatcherTest, RefusedSaveDoesNotWrite)
{
  const std::optional<starfinder_Response> response{
      roundTrip(request(starfinder_Request_config_save_tag),
                std::unexpected{RejectReason::AXES_MOVING}, 900)};
  EXPECT_EQ(reasonOf(response), starfinder_RejectReason_REJECT_REASON_AXES_MOVING);
  EXPECT_EQ(m_settings.saveCount(), 0);
}

TEST_F(CommandDispatcherTest, FailedSaveKeepsUnsaved)
{
  ASSERT_EQ(resultOf(roundTrip(configSet(kpConfig(core::AZ, 0.02)), {}, 900)),
            starfinder_Response_config_set_tag);
  m_settings.failSaves(true);
  const std::optional<starfinder_Response> response{
      roundTrip(request(starfinder_Request_config_save_tag), {}, 1000)};
  EXPECT_EQ(reasonOf(response), starfinder_RejectReason_REJECT_REASON_SAVE_FAILED);
  EXPECT_TRUE(m_config.snapshot().unsaved);
  EXPECT_DOUBLE_EQ(currentKp(core::AZ), 0.02);
}

} // namespace

// ----- OTA ---------------------------------------------------------------------------------

namespace
{
/// An `OtaBegin` request.
///
/// @param[in] sizeBytes the announced size.
///
/// @return the request, with a hash of bytes 1..32.
starfinder_Request otaBegin(uint32_t sizeBytes)
{
  starfinder_Request req{request(starfinder_Request_ota_begin_tag)};
  req.command.ota_begin.size_bytes = sizeBytes;
  for (std::size_t i{}; i < sizeof(req.command.ota_begin.sha256); ++i)
  {
    req.command.ota_begin.sha256[i] = static_cast<uint8_t>(i + 1);
  }
  return req;
}
} // namespace

TEST_F(CommandDispatcherTest, OtaBeginQueuesIntent)
{
  const auto intent{as<core::BeginUpdateIntent_t>(bodyOf(queued(700, otaBegin(4096))))};
  ASSERT_TRUE(intent);
  const core::BeginUpdateIntent_t body{intent.value_or(core::BeginUpdateIntent_t{})};
  EXPECT_EQ(body.sizeBytes, 4096U);
  for (std::size_t i{}; i < body.sha256.size(); ++i)
  {
    EXPECT_EQ(body.sha256.at(i), i + 1) << i;
  }
  EXPECT_TRUE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, OtaBeginZeroSizeIsInvalid)
{
  const auto rejection{rejectionOf(immediate(700, otaBegin(0)))};
  EXPECT_EQ(rejection, (std::pair<starfinder_RejectReason, std::string_view>{
                           starfinder_RejectReason_REJECT_REASON_INVALID, "size_bytes"}));
  EXPECT_FALSE(m_dispatcher.inFlight());
}

TEST_F(CommandDispatcherTest, OtaBeginAcceptedRepliesWithPort)
{
  m_dispatcher.setOtaPort(8004);
  const auto response{roundTrip(otaBegin(4096), {}, 1000)};
  ASSERT_TRUE(response);
  EXPECT_EQ(resultOf(response), starfinder_Response_ota_begin_tag);
  EXPECT_EQ(response->result.ota_begin.port, 8004U);
  EXPECT_EQ(timeOf(response), 1000U);
}

TEST_F(CommandDispatcherTest, OtaBeginRefusedMapsReason)
{
  EXPECT_EQ(reasonOf(roundTrip(otaBegin(4096), std::unexpected{RejectReason::OTA_FAILED}, 1000)),
            starfinder_RejectReason_REJECT_REASON_OTA_FAILED);
}
