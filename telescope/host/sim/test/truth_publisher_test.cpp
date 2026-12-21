/// @file
/// Tests for the simulator's truth channel.

#include "core/axis_id.hpp"
#include "sim/clock.hpp"
#include "sim/gps_stream.hpp"
#include "sim/imu.hpp"
#include "sim/mount.hpp"
#include "sim/truth_publisher.hpp"

#include <arpa/inet.h>
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <memory>
#include <string>
#include <string_view>

namespace
{

using ::testing::HasSubstr;
using ::testing::StartsWith;

/// @param[in] json a truth datagram.
/// @param[in] key a top-level key with a number value.
/// @return the number, or NaN if the key or its number is not found.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): the text, then a key in it; named.
double numberAfter(const std::string& json, const std::string& key)
{
  const std::string pattern{"\"" + key + "\":"};
  const std::size_t at{json.find(pattern)};
  if (at == std::string::npos)
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double value{std::numeric_limits<double>::quiet_NaN()};
  const std::string_view rest{std::string_view{json}.substr(at + pattern.size())};
  (void)std::from_chars(std::to_address(rest.begin()), std::to_address(rest.end()), value);
  return value;
}

/// A mount truth with a distinct value in every field.
sim::MountTruth_t sampleMountTruth()
{
  sim::MountTruth_t truth{};
  truth.atUs = 1'500'000;
  truth.axes.at(core::AZ) = {.axisDeg = 12.5,
                             .shaftDeg = 25.0,
                             .shaftSpeedDps = -3.25,
                             .pulseUs = 1600,
                             .commandedSpeedDps = -3.0,
                             .lowSwitch = false,
                             .highSwitch = false,
                             .lowSwitchStuck = std::nullopt,
                             .highSwitchStuck = std::nullopt,
                             .atLowStop = false,
                             .atHighStop = false,
                             .feedbackLost = true};
  truth.axes.at(core::EL) = {.axisDeg = 45.0,
                             .shaftDeg = 0.5,
                             .shaftSpeedDps = 0.0,
                             .pulseUs = std::nullopt,
                             .commandedSpeedDps = 0.0,
                             .lowSwitch = true,
                             .highSwitch = false,
                             .lowSwitchStuck = true,
                             .highSwitchStuck = std::nullopt,
                             .atLowStop = true,
                             .atHighStop = false,
                             .feedbackLost = false};
  truth.axes.at(core::FOCUS) = {.axisDeg = -1.0,
                                .shaftDeg = -2.0,
                                .shaftSpeedDps = 7.0,
                                .pulseUs = 1400,
                                .commandedSpeedDps = 7.5,
                                .lowSwitch = false,
                                .highSwitch = true,
                                .lowSwitchStuck = std::nullopt,
                                .highSwitchStuck = false,
                                .atLowStop = false,
                                .atHighStop = true,
                                .feedbackLost = false};
  return truth;
}

/// A truth with a distinct value in every field.
sim::SimTruth_t sampleTruth()
{
  return {.mount = sampleMountTruth(), .tubeAzDeg = 32.5, .tubeElDeg = 44.75, .gpsFix = true};
}

TEST(TruthJson, WritesEveryField)
{
  EXPECT_EQ(
      sim::truthJson(sampleTruth()),
      "{\"t_us\":1500000,\"tube_az_deg\":32.5,\"tube_el_deg\":44.75,\"gps_fix\":true,"
      "\"az\":{\"axis_deg\":12.5,\"shaft_deg\":25,\"shaft_speed_dps\":-3.25,\"pulse_us\":1600,"
      "\"commanded_speed_dps\":-3,\"low_switch\":false,\"high_switch\":false,"
      "\"low_switch_stuck\":null,\"high_switch_stuck\":null,\"at_low_stop\":false,"
      "\"at_high_stop\":false,\"feedback_lost\":true},"
      "\"el\":{\"axis_deg\":45,\"shaft_deg\":0.5,\"shaft_speed_dps\":0,\"pulse_us\":null,"
      "\"commanded_speed_dps\":0,\"low_switch\":true,\"high_switch\":false,"
      "\"low_switch_stuck\":true,\"high_switch_stuck\":null,\"at_low_stop\":true,"
      "\"at_high_stop\":false,\"feedback_lost\":false},"
      "\"focus\":{\"axis_deg\":-1,\"shaft_deg\":-2,\"shaft_speed_dps\":7,\"pulse_us\":1400,"
      "\"commanded_speed_dps\":7.5,\"low_switch\":false,\"high_switch\":true,"
      "\"low_switch_stuck\":null,\"high_switch_stuck\":false,\"at_low_stop\":false,"
      "\"at_high_stop\":true,\"feedback_lost\":false}}");
}

TEST(TruthJson, WritesNumbersThatReadBackExactly)
{
  sim::SimTruth_t truth{};
  truth.mount.axes.at(core::AZ).axisDeg = 0.1;
  EXPECT_THAT(sim::truthJson(truth), HasSubstr("\"az\":{\"axis_deg\":0.1,"));
}

TEST(TruthJson, WritesNonFiniteNumbersAsNull)
{
  sim::SimTruth_t truth{};
  truth.mount.axes.at(core::EL).shaftSpeedDps = std::numeric_limits<double>::quiet_NaN();
  truth.mount.axes.at(core::FOCUS).axisDeg = std::numeric_limits<double>::infinity();
  truth.tubeAzDeg = std::numeric_limits<double>::quiet_NaN();
  const std::string json{sim::truthJson(truth)};
  EXPECT_THAT(json, HasSubstr("\"shaft_speed_dps\":null"));
  EXPECT_THAT(json, HasSubstr("\"focus\":{\"axis_deg\":null,"));
  EXPECT_THAT(json, HasSubstr("\"tube_az_deg\":null,"));
}

/// Receives on a UDP socket bound to a free port on 127.0.0.1.
class TruthPublisherTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    m_fd = socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(m_fd, 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t length{sizeof(address)};
    // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
    ASSERT_EQ(bind(m_fd, reinterpret_cast<const sockaddr*>(&address), length), 0);
    ASSERT_EQ(getsockname(m_fd, reinterpret_cast<sockaddr*>(&address), &length), 0);
    // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast)
    m_port = ntohs(address.sin_port);
    const timeval timeout{.tv_sec = 2, .tv_usec = 0};
    ASSERT_EQ(setsockopt(m_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)), 0);
  }

  void TearDown() override
  {
    if (m_fd >= 0)
    {
      close(m_fd);
    }
  }

  /// @return the next datagram, or an empty string after the 2 s timeout.
  [[nodiscard]] std::string receive() const
  {
    std::array<char, 2048> buffer{};
    const ssize_t count{recv(m_fd, buffer.data(), buffer.size(), 0)};
    return count > 0 ? std::string{buffer.data(), static_cast<std::size_t>(count)} : std::string{};
  }

  /// @return the receiving port.
  [[nodiscard]] uint16_t port() const { return m_port; }

private:
  int m_fd{-1};      ///< The receiving socket.
  uint16_t m_port{}; ///< Its port.
};

TEST_F(TruthPublisherTest, SendsTheTruthToTheLoopbackPort)
{
  const sim::Clock clock;
  sim::MountParams_t mountParams{};
  mountParams.axes.at(core::AZ).startDeg = 30.0;
  mountParams.axes.at(core::EL).startDeg = 40.0;
  sim::Mount mount{mountParams};
  // Never fixes, so the fix is false whenever the test runs.
  sim::SimGpsStream gps{clock, sim::GpsParams_t{.neverFix = true}};
  sim::ImuParams_t imuParams{};
  imuParams.baseHeadingDeg = 20.0;
  sim::TruthPublisher publisher{clock, mount, imuParams, gps, port()};
  ASSERT_TRUE(publisher.start().has_value());

  const std::string first{receive()};
  const std::string second{receive()};
  publisher.stop();

  EXPECT_THAT(first, StartsWith("{\"t_us\":"));
  // Level base: the tube's azimuth is the heading plus the azimuth axis angle, its elevation
  // the elevation axis angle.
  EXPECT_NEAR(numberAfter(first, "tube_az_deg"), 50.0, 1e-9);
  EXPECT_NEAR(numberAfter(first, "tube_el_deg"), 40.0, 1e-9);
  EXPECT_THAT(first, HasSubstr("\"gps_fix\":false,"));
  EXPECT_THAT(first, HasSubstr("\"focus\":{\"axis_deg\":0,"));
  EXPECT_THAT(second, StartsWith("{\"t_us\":"));
}

} // namespace
