/// @file
/// TelemetryPublisher: telemetry datagrams reach the connected command client, over real sockets.

#include "config_sample.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/gps/gps.hpp"
#include "core/link/link_snapshot.hpp"
#include "core/telemetry/telemetry.hpp"
#include "fakes/fake_settings_store.hpp"
#include "loopback_socket.hpp"
#include "proto/config.pb.h"
#include "proto/telemetry.pb.h"
#include "runtime/command_server.hpp"
#include "runtime/telemetry_publisher.hpp"
#include "runtime/udp_sender.hpp"

#include <gtest/gtest.h>
#include <pb_decode.h>
#include <sys/socket.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

namespace
{

constexpr const char* HOST_A{"127.0.0.1"}; ///< First ground station.
constexpr const char* HOST_B{"127.0.0.2"}; ///< Second ground station.

using test::Socket;

/// A ground station's UDP socket.
class Receiver
{
public:
  /// @param[in] host the IPv4 address to receive on.
  /// @param[in] port the port; 0 picks a free one.
  explicit Receiver(const char* host, uint16_t port = 0) : m_socket{SOCK_DGRAM, host, port} {}

  /// @return the bound port.
  [[nodiscard]] uint16_t port() const { return m_socket.port(); }

  /// Waits up to one second for a datagram.
  ///
  /// @return the decoded message, or none if nothing arrived or it does not decode.
  std::optional<starfinder_Telemetry> receive()
  {
    m_socket.setReadTimeout(std::chrono::seconds{1});
    return read(0);
  }

  /// @return true if no datagram is waiting; on loopback a sent one is already here.
  bool empty()
  {
    (void)read(MSG_DONTWAIT);
    return m_lastSize == 0;
  }

  /// @return the size of the last datagram read, in bytes; 0 if none arrived.
  [[nodiscard]] std::size_t lastSize() const { return m_lastSize; }

private:
  /// Reads and decodes one datagram.
  ///
  /// @param[in] flags `recv` flags.
  ///
  /// @return the message, or none.
  std::optional<starfinder_Telemetry> read(int flags)
  {
    std::array<pb_byte_t, 1024> buffer{};
    const ssize_t count{recv(m_socket.fd(), buffer.data(), buffer.size(), flags)};
    m_lastSize = count > 0 ? static_cast<std::size_t>(count) : 0;
    pb_istream_t stream = pb_istream_from_buffer(buffer.data(), m_lastSize);
    starfinder_Telemetry message = starfinder_Telemetry_init_zero;
    if (count <= 0 || !pb_decode(&stream, &starfinder_Telemetry_msg, &message))
    {
      return std::nullopt;
    }
    return message;
  }

  Socket m_socket;          ///< Bound UDP socket.
  std::size_t m_lastSize{}; ///< Bytes in the last datagram read.
};

/// A publisher over a real command server, an open sender, and a receiver on `HOST_A`.
class TelemetryPublisherTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(m_server.listen(0).has_value());
    ASSERT_TRUE(m_sender.open().has_value());
  }

  /// Connects a command client and accepts it, replacing the current one.
  ///
  /// @param[in] host the client's own address.
  ///
  /// @return the client's socket.
  std::unique_ptr<Socket> connectFrom(const char* host)
  {
    auto client{std::make_unique<Socket>(SOCK_STREAM, host, 0)};
    EXPECT_TRUE(client->connectTo(m_server.port()));
    m_server.wait(1000);
    EXPECT_TRUE(m_server.acceptPending());
    return client;
  }

  /// A control snapshot of a tick.
  ///
  /// @param[in] nowUs the tick's time, in µs.
  ///
  /// @return the snapshot.
  static std::optional<core::ControlSnapshot_t> tickAt(uint64_t nowUs)
  {
    core::ControlSnapshot_t snapshot;
    snapshot.nowUs = nowUs;
    return snapshot;
  }

  runtime::CommandServer m_server;                                          ///< Socket shell.
  core::Telemetry m_telemetry{"v", 10.0F};                                  ///< At 10 Hz.
  test::FakeSettingsStore m_settings;                                       ///< Config storage.
  core::ConfigStore m_config{test::validConfig(), m_settings};              ///< The config store.
  runtime::UdpSender m_sender;                                              ///< Open sender.
  std::unique_ptr<Receiver> m_receiver{std::make_unique<Receiver>(HOST_A)}; ///< Ground station.
  runtime::TelemetryPublisher m_publisher{m_server, m_telemetry, m_sender, m_config,
                                          m_receiver->port()}; ///< Under test.
};

TEST_F(TelemetryPublisherTest, SendsToTheConnectedClient)
{
  const auto client{connectFrom(HOST_A)};

  m_publisher.publish(tickAt(5'000'000), {.freeHeapBytes = 1234});

  const std::optional<starfinder_Telemetry> message{m_receiver->receive()};
  if (!message)
  {
    FAIL() << "no datagram";
  }
  EXPECT_EQ(message->telescope_time_us, 5'000'000U);
  EXPECT_EQ(message->system.free_heap_bytes, 1234U);
}

TEST_F(TelemetryPublisherTest, SendsTheCameraSnapshot)
{
  const auto client{connectFrom(HOST_A)};

  m_publisher.publish(tickAt(5'000'000),
                      {.camera = {.state = core::CameraState::CAPTURING, .photosFailed = 2}});

  const std::optional<starfinder_Telemetry> message{m_receiver->receive()};
  if (!message)
  {
    FAIL() << "no datagram";
  }
  EXPECT_EQ(message->camera.state, starfinder_CameraState_State_STATE_CAPTURING);
  EXPECT_EQ(message->camera.photos_failed, 2U);
}

TEST_F(TelemetryPublisherTest, ReportsTheLogLinesDropped)
{
  const auto client{connectFrom(HOST_A)};

  m_publisher.publish(tickAt(5'000'000), {.freeHeapBytes = 1234, .logLinesDropped = 17});

  const std::optional<starfinder_Telemetry> message{m_receiver->receive()};
  if (!message)
  {
    FAIL() << "no datagram";
  }
  EXPECT_EQ(message->system.log_lines_dropped, 17U);
}

TEST_F(TelemetryPublisherTest, ReportsTheConfigSnapshot)
{
  starfinder_Config change starfinder_Config_init_zero;
  change.has_az = true;
  change.az.has_pid = true;
  change.az.pid.has_kp = true;
  change.az.pid.kp = 0.02;
  ASSERT_TRUE(m_config.stage(change).has_value());
  (void)m_config.commit();
  const auto client{connectFrom(HOST_A)};

  m_publisher.publish(tickAt(5'000'000), {.freeHeapBytes = 1234});

  const std::optional<starfinder_Telemetry> message{m_receiver->receive()};
  if (!message)
  {
    FAIL() << "no datagram";
  }
  EXPECT_TRUE(message->system.config_unsaved);
  EXPECT_EQ(message->system.config_source,
            starfinder_SystemState_ConfigSource_CONFIG_SOURCE_DEFAULTS);
}

TEST_F(TelemetryPublisherTest, SendsTheFix)
{
  const auto client{connectFrom(HOST_A)};

  m_publisher.publish(tickAt(5'000'000), {.gps = core::GpsFix_t{.latDeg = -33.8583333,
                                                                .lonDeg = 151.2125,
                                                                .altM = 46.9,
                                                                .utcUnixMs = 1'797'304'365'000,
                                                                .ageUs = 250'000}});

  const std::optional<starfinder_Telemetry> message{m_receiver->receive()};
  if (!message)
  {
    FAIL() << "no datagram";
  }
  ASSERT_TRUE(message->has_gps);
  EXPECT_EQ(message->gps.lat_deg, -33.8583333);
  EXPECT_EQ(message->gps.lon_deg, 151.2125);
  EXPECT_FLOAT_EQ(message->gps.alt_m, 46.9F);
  EXPECT_EQ(message->gps.utc_unix_ms, 1'797'304'365'000);
  EXPECT_EQ(message->gps.age_us, 250'000U);
}

TEST_F(TelemetryPublisherTest, NotDueWithoutAClient)
{
  EXPECT_FALSE(m_publisher.due(1'000'000));

  const auto client{connectFrom(HOST_A)};

  EXPECT_TRUE(m_publisher.due(1'000'000));
}

TEST_F(TelemetryPublisherTest, NotDueAfterTheClientLeaves)
{
  const auto client{connectFrom(HOST_A)};
  ASSERT_TRUE(m_publisher.due(1'000'000));

  m_server.closeClient();

  EXPECT_FALSE(m_publisher.due(1'100'000));
}

TEST_F(TelemetryPublisherTest, SendsNothingBeforeTheFirstTick)
{
  const auto client{connectFrom(HOST_A)};

  m_publisher.publish(std::nullopt, {.freeHeapBytes = 1234});

  EXPECT_TRUE(m_receiver->empty());
  EXPECT_EQ(m_sender.drops(), 0U);
}

TEST_F(TelemetryPublisherTest, FollowsTheCurrentClient)
{
  Receiver receiverB{HOST_B, m_receiver->port()};
  const auto clientA{connectFrom(HOST_A)};
  const auto clientB{connectFrom(HOST_B)};

  m_publisher.publish(tickAt(5'000'000), {.freeHeapBytes = 1234});

  EXPECT_TRUE(receiverB.receive().has_value());
  EXPECT_TRUE(m_receiver->empty());
}

TEST_F(TelemetryPublisherTest, NoListenerLeavesTheCommandLinkUp)
{
  const auto client{connectFrom(HOST_A)};
  m_receiver.reset();

  for (int i{0}; i < 5; ++i)
  {
    m_publisher.publish(tickAt(5'000'000), {.freeHeapBytes = 1234});
  }

  EXPECT_TRUE(m_server.hasClient());
  const std::array<std::byte, 3> sent{std::byte{1}, std::byte{2}, std::byte{3}};
  ASSERT_EQ(send(client->fd(), sent.data(), sent.size(), 0), 3);
  m_server.wait(1000);
  std::array<std::byte, 8> received{};
  EXPECT_EQ(m_server.receive(received), std::optional<std::size_t>{3});
}

TEST_F(TelemetryPublisherTest, CountsBytesSentOnTopOfTheLinks)
{
  const auto client{connectFrom(HOST_A)};
  m_publisher.publish(tickAt(5'000'000), {.freeHeapBytes = 1234});
  ASSERT_TRUE(m_receiver->receive().has_value());
  const std::size_t firstSize{m_receiver->lastSize()};
  core::LinkSnapshot_t link;
  link.bytesOut = 100;

  m_publisher.publish(tickAt(5'100'000), {.link = link});

  const std::optional<starfinder_Telemetry> second{m_receiver->receive()};
  if (!second)
  {
    FAIL() << "no datagram";
  }
  EXPECT_EQ(second->system.link.bytes_out, 100U + firstSize);
  EXPECT_EQ(second->system.link.udp_drops, 0U);
}

TEST_F(TelemetryPublisherTest, ReportsTheSendersDrops)
{
  const auto client{connectFrom(HOST_A)};
  // Larger than any UDP datagram, so the send fails.
  const std::array<std::byte, 70'000> tooLarge{};
  m_sender.send(INADDR_LOOPBACK, m_receiver->port(), tooLarge);

  m_publisher.publish(tickAt(5'000'000), {.freeHeapBytes = 1234});

  const std::optional<starfinder_Telemetry> message{m_receiver->receive()};
  if (!message)
  {
    FAIL() << "no datagram";
  }
  EXPECT_EQ(message->system.link.udp_drops, 1U);
}

TEST(UdpSender, CountsEverySendOnAnUnopenedSocketAsADrop)
{
  runtime::UdpSender sender;
  const std::array<std::byte, 3> bytes{};

  sender.send(INADDR_LOOPBACK, 9, bytes);
  sender.send(INADDR_LOOPBACK, 9, bytes);

  EXPECT_EQ(sender.drops(), 2U);
  EXPECT_EQ(sender.bytesOut(), 0U);
}

} // namespace
