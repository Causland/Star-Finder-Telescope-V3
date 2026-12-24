/// @file
/// NetworkLoop: framing, Hello-first, the in-flight rule, and link state over a real socket.

#include "config_sample.hpp"
#include "core/config/config_store.hpp"
#include "core/dispatch/command_dispatcher.hpp"
#include "core/link/framing.hpp"
#include "core/link/link_snapshot.hpp"
#include "core/link_state.hpp"
#include "core/telemetry/telemetry.hpp"
#include "fakes/fake_settings_store.hpp"
#include "proto/command.pb.h"
#include "runtime/command_server.hpp"
#include "runtime/network_loop.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <pb_decode.h>
#include <pb_encode.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <variant>
#include <vector>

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

/// A `Hello` request at the current protocol version.
///
/// @return the request.
starfinder_Request hello()
{
  starfinder_Request req{request(starfinder_Request_hello_tag)};
  req.command.hello.protocol_version = starfinder_ProtocolVersion_PROTOCOL_VERSION_CURRENT;
  return req;
}

/// A `TrajectoryAppend` request with one point.
///
/// @param[in] tUs the point's time, in µs.
///
/// @return the request.
starfinder_Request appendOne(uint64_t tUs)
{
  starfinder_Request req{request(starfinder_Request_trajectory_append_tag)};
  req.command.trajectory_append.trajectory_id = 7;
  req.command.trajectory_append.points_count = 1;
  req.command.trajectory_append.points[0] = {.t_us = tUs, .az_deg = 10.0F, .el_deg = 45.0F};
  return req;
}

/// Encodes a request with its length prefix, as the ground station sends it.
///
/// @param[in] req the request.
///
/// @return the frame bytes.
std::vector<std::byte> frameOf(const starfinder_Request& req)
{
  std::vector<std::byte> bytes(starfinder_Request_size + core::MAX_PREFIX_BYTES);
  // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast): std::byte and uint8_t alias.
  pb_ostream_t stream =
      pb_ostream_from_buffer(reinterpret_cast<pb_byte_t*>(bytes.data()), bytes.size());
  // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast)
  EXPECT_TRUE(pb_encode_ex(&stream, &starfinder_Request_msg, &req, PB_ENCODE_DELIMITED));
  bytes.resize(stream.bytes_written);
  return bytes;
}

/// Blocking client socket on 127.0.0.1 that speaks length-prefixed frames; reads time out
/// after one second so a missing response fails the test instead of hanging it.
class Client
{
public:
  /// Connects to the server.
  ///
  /// @param[in] port server port on 127.0.0.1.
  explicit Client(uint16_t port) : m_fd{socket(AF_INET, SOCK_STREAM, 0)}
  {
    const timeval timeout{.tv_sec = 1, .tv_usec = 0};
    setsockopt(m_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
    connected =
        m_fd >= 0 && connect(m_fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0;
    // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast)
  }
  Client(const Client&) = delete;
  Client& operator=(const Client&) = delete;
  Client(Client&&) = delete;
  Client& operator=(Client&&) = delete;
  /// Closes the socket.
  ~Client()
  {
    if (m_fd >= 0)
    {
      close(m_fd);
    }
  }

  /// Sends all of `bytes`.
  ///
  /// @param[in] bytes the bytes.
  void send(std::span<const std::byte> bytes)
  {
    if (m_fd < 0)
    {
      FAIL() << "no socket";
    }
    EXPECT_EQ(::send(m_fd, bytes.data(), bytes.size(), 0), static_cast<ssize_t>(bytes.size()));
    m_bytesSent += bytes.size();
  }

  /// Sends one request frame.
  ///
  /// @param[in] req the request.
  // cppcheck-suppress functionStatic ; false positive: it calls the non-static overload.
  void send(const starfinder_Request& req) { send(frameOf(req)); }

  /// Reads one response frame, waiting up to the read timeout.
  ///
  /// @return the response; none on timeout, EOF, or a frame that does not decode.
  [[nodiscard]] std::optional<starfinder_Response> read()
  {
    std::array<std::byte, core::MAX_RESPONSE_FRAME> frame{};
    std::size_t length{};
    for (;;)
    {
      if (length == core::MAX_PREFIX_BYTES || recv(m_fd, &frame.at(length), 1, 0) != 1)
      {
        return std::nullopt;
      }
      ++length;
      const auto prefix{core::parseLength(std::span{frame}.first(length))};
      if (!prefix)
      {
        return std::nullopt;
      }
      if (*prefix)
      {
        const std::size_t payload{static_cast<std::size_t>((*prefix)->length)};
        if (payload > starfinder_Response_size ||
            (payload > 0 &&
             recv(m_fd, &frame.at(length), payload, MSG_WAITALL) != static_cast<ssize_t>(payload)))
        {
          return std::nullopt;
        }
        m_bytesRead += length + payload;
        starfinder_Response response = starfinder_Response_init_zero;
        // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast): std::byte and uint8_t.
        pb_istream_t stream =
            pb_istream_from_buffer(reinterpret_cast<pb_byte_t*>(&frame.at(length)), payload);
        // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast)
        if (!pb_decode(&stream, &starfinder_Response_msg, &response))
        {
          return std::nullopt;
        }
        return response;
      }
    }
  }

  /// Whether the server closed the connection: a read returns EOF within the timeout.
  ///
  /// @return true on EOF.
  [[nodiscard]] bool readsEof() const
  {
    std::byte byte{};
    return recv(m_fd, &byte, 1, 0) == 0;
  }

  /// Whether nothing is waiting to be read right now.
  ///
  /// @return true when a non-blocking read would block.
  [[nodiscard]] bool nothingWaiting() const
  {
    std::byte byte{};
    return recv(m_fd, &byte, 1, MSG_DONTWAIT) < 0 && (errno == EAGAIN || errno == EWOULDBLOCK);
  }

  /// @return total bytes this client sent.
  [[nodiscard]] std::size_t bytesSent() const { return m_bytesSent; }

  /// @return total bytes of the responses this client read.
  [[nodiscard]] std::size_t bytesRead() const { return m_bytesRead; }

  bool connected{}; ///< Whether `connect` succeeded.

private:
  int m_fd;                  ///< Socket descriptor.
  std::size_t m_bytesSent{}; ///< Bytes sent.
  std::size_t m_bytesRead{}; ///< Bytes of responses read.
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

/// The rejection reason of a response, or 0 (`UNSPECIFIED`) when it is not a rejection.
///
/// @param[in] response a response, or none.
///
/// @return the reason.
starfinder_RejectReason reasonOf(const std::optional<starfinder_Response>& response)
{
  return response && response->which_result == starfinder_Response_rejected_tag
             ? response->result.rejected.reason
             : starfinder_RejectReason{};
}

/// A listening server, a dispatcher, and the loop under test.
class NetworkLoopTest : public ::testing::Test
{
protected:
  void SetUp() override { ASSERT_TRUE(m_server.listen(0).has_value()); }

  /// Waits (bounded) for socket activity, then runs one pass.
  ///
  /// @param[in] nowUs the pass's time, in µs.
  /// @param[in] results the tick results to deliver.
  ///
  /// @return the intent the pass produced, or none.
  std::optional<core::Intent_t> pass(uint64_t nowUs,
                                     std::span<const core::IntentResult_t> results = {})
  {
    m_server.wait(50);
    return m_loop.step(nowUs, results);
  }

  /// Connects a client and runs a pass so the loop accepts it.
  ///
  /// @param[in] nowUs the pass's time, in µs.
  ///
  /// @return the client.
  std::unique_ptr<Client> connectClient(uint64_t nowUs = 0)
  {
    auto client{std::make_unique<Client>(m_server.port())};
    EXPECT_TRUE(client->connected);
    EXPECT_FALSE(pass(nowUs).has_value());
    return client;
  }

  /// Connects a client and completes the Hello exchange.
  ///
  /// @return the client.
  std::unique_ptr<Client> helloClient()
  {
    auto client{connectClient()};
    client->send(hello());
    EXPECT_FALSE(pass(0).has_value());
    EXPECT_EQ(resultOf(client->read()), starfinder_Response_hello_tag);
    return client;
  }

  runtime::CommandServer m_server;                             ///< Real socket shell.
  core::Telemetry m_telemetry{"v-test", 10.0F};                ///< Owner of the telemetry rate.
  test::FakeSettingsStore m_settings;                          ///< Config storage.
  core::ConfigStore m_config{test::validConfig(), m_settings}; ///< The config store.
  core::CommandDispatcher m_dispatcher{"v-test", m_telemetry, m_config,
                                       nullptr};                  ///< Real dispatcher.
  runtime::NetworkLoop m_loop{m_server, m_dispatcher, 3'000'000}; ///< Under test.
};

TEST_F(NetworkLoopTest, HelloIsAnsweredWithVersions)
{
  auto client{connectClient()};
  client->send(hello());
  EXPECT_FALSE(pass(10).has_value());

  const auto response{client->read()};
  ASSERT_EQ(resultOf(response), starfinder_Response_hello_tag);
  const starfinder_HelloReply reply{response.value_or(starfinder_Response{}).result.hello};
  EXPECT_EQ(reply.protocol_version, 1U);
  EXPECT_STREQ(reply.firmware_version, "v-test");
}

TEST_F(NetworkLoopTest, RequestBeforeHelloIsRejectedAndConnectionStaysOpen)
{
  auto client{connectClient()};
  client->send(request(starfinder_Request_ping_tag));
  EXPECT_FALSE(pass(10).has_value());
  EXPECT_EQ(reasonOf(client->read()), starfinder_RejectReason_REJECT_REASON_HELLO_FIRST);

  client->send(hello());
  client->send(request(starfinder_Request_ping_tag));
  EXPECT_FALSE(pass(20).has_value());
  EXPECT_EQ(resultOf(client->read()), starfinder_Response_hello_tag);
  EXPECT_EQ(resultOf(client->read()), starfinder_Response_accepted_tag);
}

TEST_F(NetworkLoopTest, NewConnectionNeedsHelloAgain)
{
  const auto first{helloClient()};
  auto second{std::make_unique<Client>(m_server.port())};
  second->send(request(starfinder_Request_ping_tag));
  EXPECT_FALSE(pass(10).has_value());
  EXPECT_EQ(reasonOf(second->read()), starfinder_RejectReason_REJECT_REASON_HELLO_FIRST);
}

TEST_F(NetworkLoopTest, QueuedRequestReturnsIntentAndAnswersWithTickTime)
{
  auto client{helloClient()};
  client->send(request(starfinder_Request_trajectory_start_tag));
  const auto intent{pass(10)};
  if (!intent)
  {
    FAIL() << "no intent";
  }
  EXPECT_TRUE(std::holds_alternative<core::StartTrajectoryIntent_t>(intent->body));
  EXPECT_TRUE(client->nothingWaiting());

  const std::array<core::IntentResult_t, 1> results{
      {{.tag = intent->tag, .result = {}, .nowUs = 777}}};
  EXPECT_FALSE(pass(20, results).has_value());
  const auto response{client->read()};
  EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag);
  EXPECT_EQ(response ? response->telescope_time_us : 0U, 777U);
}

TEST_F(NetworkLoopTest, ManyPipelinedRequestsAnsweredInOrder)
{
  auto client{helloClient()};
  std::vector<std::byte> bytes;
  for (uint64_t i{}; i < 8; ++i)
  {
    const auto frame{frameOf(appendOne((i + 1) * 1'000'000))};
    bytes.insert(bytes.end(), frame.begin(), frame.end());
  }
  const auto start{frameOf(request(starfinder_Request_trajectory_start_tag))};
  bytes.insert(bytes.end(), start.begin(), start.end());
  client->send(bytes);

  std::optional<core::Intent_t> intent{pass(100)};
  for (uint64_t i{}; i < 9; ++i)
  {
    if (!intent)
    {
      FAIL() << "no intent for request " << i;
    }
    if (i < 8)
    {
      EXPECT_TRUE(std::holds_alternative<core::TrajectoryAppendIntent_t>(intent->body));
    }
    else
    {
      EXPECT_TRUE(std::holds_alternative<core::StartTrajectoryIntent_t>(intent->body));
    }
    const std::array<core::IntentResult_t, 1> results{
        {{.tag = intent->tag, .result = {}, .nowUs = 1000 + i}}};
    intent = pass(200 + i, results);
  }
  EXPECT_FALSE(intent.has_value());

  for (uint64_t i{}; i < 9; ++i)
  {
    const auto response{client->read()};
    EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag) << "response " << i;
    EXPECT_EQ(response ? response->telescope_time_us : 0U, 1000 + i) << "response " << i;
  }
}

TEST_F(NetworkLoopTest, BusyAnswersInFlightRequest)
{
  auto client{helloClient()};
  client->send(request(starfinder_Request_trajectory_start_tag));
  ASSERT_TRUE(pass(10).has_value());
  m_loop.busy(5);
  const auto response{client->read()};
  EXPECT_EQ(reasonOf(response), starfinder_RejectReason_REJECT_REASON_BUSY);
  EXPECT_EQ(response ? response->telescope_time_us : 0U, 5U);

  client->send(request(starfinder_Request_ping_tag));
  EXPECT_FALSE(pass(20).has_value());
  EXPECT_EQ(resultOf(client->read()), starfinder_Response_accepted_tag);
}

TEST_F(NetworkLoopTest, OversizeFrameClosesConnection)
{
  // Sent before the first pass, so the connection is accepted and closed in the same pass.
  const auto client{std::make_unique<Client>(m_server.port())};
  // Two-byte varint of starfinder_Request_size + 1.
  constexpr std::size_t OVERSIZE{starfinder_Request_size + 1};
  static_assert(OVERSIZE >= (1U << 7) && OVERSIZE < (1U << 14));
  const std::array<std::byte, 2> prefix{std::byte{(OVERSIZE & 0x7FU) | 0x80U},
                                        std::byte{OVERSIZE >> 7}};
  client->send(prefix);
  EXPECT_FALSE(pass(10).has_value());
  EXPECT_TRUE(client->readsEof());
  EXPECT_EQ(m_loop.snapshot().state, core::LinkState::DISCONNECTED);
  EXPECT_EQ(m_loop.snapshot().connections, 1U);
}

TEST_F(NetworkLoopTest, UndecodableFrameClosesConnection)
{
  auto client{helloClient()};
  const std::array<std::byte, 4> frame{std::byte{0x03}, std::byte{0xFF}, std::byte{0xFF},
                                       std::byte{0xFF}};
  client->send(frame);
  EXPECT_FALSE(pass(10).has_value());
  EXPECT_TRUE(client->readsEof());
}

TEST_F(NetworkLoopTest, PartialFrameDiscardedOnReconnect)
{
  auto first{connectClient()};
  std::vector<std::byte> bytes{frameOf(hello())};
  const auto ping{frameOf(request(starfinder_Request_ping_tag))};
  bytes.insert(bytes.end(), ping.begin(),
               ping.begin() + static_cast<std::ptrdiff_t>(ping.size() / 2));
  first->send(bytes);
  EXPECT_FALSE(pass(10).has_value());
  EXPECT_EQ(resultOf(first->read()), starfinder_Response_hello_tag);
  first.reset();

  auto second{std::make_unique<Client>(m_server.port())};
  second->send(hello());
  second->send(request(starfinder_Request_ping_tag));
  EXPECT_FALSE(pass(20).has_value());
  EXPECT_EQ(resultOf(second->read()), starfinder_Response_hello_tag);
  EXPECT_EQ(resultOf(second->read()), starfinder_Response_accepted_tag);
}

TEST_F(NetworkLoopTest, EmptyFrameAfterHelloIsInvalidCommand)
{
  auto client{helloClient()};
  const std::array<std::byte, 1> empty{std::byte{0x00}};
  client->send(empty);
  EXPECT_FALSE(pass(10).has_value());
  const auto response{client->read()};
  EXPECT_EQ(reasonOf(response), starfinder_RejectReason_REJECT_REASON_INVALID);
  EXPECT_EQ(std::string_view{response ? response->result.rejected.detail : ""}, "command");

  client->send(request(starfinder_Request_ping_tag));
  EXPECT_FALSE(pass(20).has_value());
  EXPECT_EQ(resultOf(client->read()), starfinder_Response_accepted_tag);
}

TEST_F(NetworkLoopTest, SecondHelloIsAnswered)
{
  auto client{connectClient()};
  client->send(hello());
  client->send(hello());
  EXPECT_FALSE(pass(10).has_value());
  EXPECT_EQ(resultOf(client->read()), starfinder_Response_hello_tag);
  EXPECT_EQ(resultOf(client->read()), starfinder_Response_hello_tag);
}

TEST_F(NetworkLoopTest, FramesBeyondThePassCapWaitForTheNextPass)
{
  static_assert(runtime::MAX_FRAMES_PER_PASS == 8);
  auto client{helloClient()};
  std::vector<std::byte> bytes;
  const auto ping{frameOf(request(starfinder_Request_ping_tag))};
  for (int i{}; i < 10; ++i)
  {
    bytes.insert(bytes.end(), ping.begin(), ping.end());
  }
  client->send(bytes);

  EXPECT_FALSE(pass(10).has_value());
  for (int i{}; i < 8; ++i)
  {
    EXPECT_EQ(resultOf(client->read()), starfinder_Response_accepted_tag) << "ping " << i;
  }
  EXPECT_TRUE(client->nothingWaiting());

  EXPECT_FALSE(pass(20).has_value());
  for (int i{}; i < 2; ++i)
  {
    const auto response{client->read()};
    EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag) << "ping " << 8 + i;
    EXPECT_EQ(response ? response->telescope_time_us : 0U, 20U);
  }
  EXPECT_TRUE(client->nothingWaiting());
}

TEST_F(NetworkLoopTest, ResultAfterReplacementIsNotSent)
{
  auto first{helloClient()};
  first->send(request(starfinder_Request_trajectory_start_tag));
  const auto intent{pass(10)};
  if (!intent)
  {
    FAIL() << "no intent";
  }

  auto second{connectClient(20)};
  const std::array<core::IntentResult_t, 1> results{
      {{.tag = intent->tag, .result = {}, .nowUs = 30}}};
  EXPECT_FALSE(pass(30, results).has_value());
  EXPECT_TRUE(second->nothingWaiting());

  second->send(hello());
  second->send(request(starfinder_Request_ping_tag));
  EXPECT_FALSE(pass(40).has_value());
  EXPECT_EQ(resultOf(second->read()), starfinder_Response_hello_tag);
  const auto response{second->read()};
  EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag);
  EXPECT_EQ(response ? response->telescope_time_us : 0U, 40U);
}

TEST_F(NetworkLoopTest, ResultAfterDropIsDiscardedAndNextClientIsServed)
{
  auto first{helloClient()};
  first->send(request(starfinder_Request_trajectory_start_tag));
  const auto intent{pass(10)};
  if (!intent)
  {
    FAIL() << "no intent";
  }
  first.reset();

  const std::array<core::IntentResult_t, 1> results{
      {{.tag = intent->tag, .result = {}, .nowUs = 30}}};
  EXPECT_FALSE(pass(30, results).has_value());

  auto second{connectClient(40)};
  second->send(hello());
  second->send(request(starfinder_Request_ping_tag));
  EXPECT_FALSE(pass(50).has_value());
  EXPECT_EQ(resultOf(second->read()), starfinder_Response_hello_tag);
  const auto response{second->read()};
  EXPECT_EQ(resultOf(response), starfinder_Response_accepted_tag);
  EXPECT_EQ(response ? response->telescope_time_us : 0U, 50U);
}

TEST_F(NetworkLoopTest, LinkStateFollowsConnectionAndSilence)
{
  EXPECT_FALSE(pass(0).has_value());
  EXPECT_EQ(m_loop.snapshot().state, core::LinkState::DISCONNECTED);

  auto client{connectClient(0)};
  EXPECT_EQ(m_loop.snapshot().state, core::LinkState::CONNECTED);

  EXPECT_FALSE(pass(3'000'001).has_value());
  EXPECT_EQ(m_loop.snapshot().state, core::LinkState::SILENT);

  client->send(hello());
  EXPECT_FALSE(pass(3'000'002).has_value());
  EXPECT_EQ(m_loop.snapshot().state, core::LinkState::CONNECTED);
  EXPECT_EQ(resultOf(client->read()), starfinder_Response_hello_tag);

  client.reset();
  EXPECT_FALSE(pass(3'000'003).has_value());
  EXPECT_EQ(m_loop.snapshot().state, core::LinkState::DISCONNECTED);
}

TEST_F(NetworkLoopTest, SnapshotCountsConnectionsAndBytes)
{
  const auto first{helloClient()};
  const auto second{helloClient()};

  const core::LinkSnapshot_t snapshot{m_loop.snapshot()};
  EXPECT_EQ(snapshot.connections, 2U);
  EXPECT_EQ(snapshot.bytesIn, first->bytesSent() + second->bytesSent());
  EXPECT_EQ(snapshot.bytesOut, first->bytesRead() + second->bytesRead());
  EXPECT_GT(snapshot.bytesIn, 0U);
  EXPECT_GT(snapshot.bytesOut, 0U);
}

} // namespace
