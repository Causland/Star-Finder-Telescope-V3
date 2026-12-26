/// @file
/// LogPublisher: log lines reach the connected command client, over real sockets.

#include "core/log/log_line.hpp"
#include "loopback_socket.hpp"
#include "proto/log.pb.h"
#include "runtime/command_server.hpp"
#include "runtime/log_publisher.hpp"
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
#include <string>
#include <string_view>

namespace
{

constexpr const char* HOST_A{"127.0.0.1"}; ///< First ground station.
constexpr const char* HOST_B{"127.0.0.2"}; ///< Second ground station.

using test::Socket;

/// A decoded log line.
struct Received_t
{
  std::string text; ///< The text.
  bool truncated{}; ///< The sender cut the line.
};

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
  /// @return the decoded line, or none if nothing arrived or it does not decode.
  std::optional<Received_t> receive()
  {
    m_socket.setReadTimeout(std::chrono::seconds{1});
    return read(0);
  }

  /// @return true if no datagram is waiting; on loopback a sent one is already here.
  bool empty() { return !read(MSG_DONTWAIT).has_value() && m_lastSize == 0; }

private:
  /// Reads and decodes one datagram.
  ///
  /// @param[in] flags `recv` flags.
  ///
  /// @return the line, or none.
  std::optional<Received_t> read(int flags)
  {
    std::array<pb_byte_t, 512> buffer{};
    const ssize_t count{recv(m_socket.fd(), buffer.data(), buffer.size(), flags)};
    m_lastSize = count > 0 ? static_cast<std::size_t>(count) : 0;
    pb_istream_t stream = pb_istream_from_buffer(buffer.data(), m_lastSize);
    starfinder_LogLine message = starfinder_LogLine_init_zero;
    if (count <= 0 || !pb_decode(&stream, &starfinder_LogLine_msg, &message))
    {
      return std::nullopt;
    }
    return Received_t{.text = static_cast<const char*>(message.text),
                      .truncated = message.truncated};
  }

  Socket m_socket;          ///< Bound UDP socket.
  std::size_t m_lastSize{}; ///< Bytes in the last datagram read.
};

/// A publisher over a real command server, an open sender, and a receiver on `HOST_A`.
class LogPublisherTest : public ::testing::Test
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

  runtime::CommandServer m_server;                                           ///< Socket shell.
  runtime::UdpSender m_sender;                                               ///< Open sender.
  std::unique_ptr<Receiver> m_receiver{std::make_unique<Receiver>(HOST_A)};  ///< Ground station.
  runtime::LogPublisher m_publisher{m_server, m_sender, m_receiver->port()}; ///< Under test.
};

TEST_F(LogPublisherTest, ALineReachesTheConnectedClient)
{
  const auto client{connectFrom(HOST_A)};

  m_publisher.send(core::makeLogLine(core::LogLevel::INFO, "I (1234) event: mode Manual"));

  const std::optional<Received_t> line{m_receiver->receive()};
  if (!line)
  {
    FAIL() << "no datagram";
  }
  EXPECT_EQ(line->text, "I (1234) event: mode Manual");
  EXPECT_FALSE(line->truncated);
}

TEST_F(LogPublisherTest, NothingIsSentWithoutAClient)
{
  m_publisher.send(core::makeLogLine(core::LogLevel::INFO, "nobody listens"));

  EXPECT_TRUE(m_receiver->empty());
  EXPECT_EQ(m_sender.bytesOut(), 0U);
  EXPECT_EQ(m_sender.drops(), 0U);
}

TEST_F(LogPublisherTest, NothingIsSentAfterTheClientLeaves)
{
  const auto client{connectFrom(HOST_A)};
  m_server.closeClient();

  m_publisher.send(core::makeLogLine(core::LogLevel::INFO, "gone"));

  EXPECT_TRUE(m_receiver->empty());
}

TEST_F(LogPublisherTest, ALongLineKeepsItsTruncatedFlag)
{
  const auto client{connectFrom(HOST_A)};
  const core::LogLine_t cut{core::makeLogLine(core::LogLevel::WARN, std::string(300, 'x'))};
  ASSERT_TRUE(cut.truncated);

  m_publisher.send(cut);

  const std::optional<Received_t> line{m_receiver->receive()};
  if (!line)
  {
    FAIL() << "no datagram";
  }
  EXPECT_EQ(line->text, std::string(core::LOG_TEXT_MAX, 'x'));
  EXPECT_TRUE(line->truncated);
}

TEST_F(LogPublisherTest, AfterAReplacementConnectionLinesGoToTheNewClientOnly)
{
  Receiver receiverB{HOST_B, m_receiver->port()};
  const auto clientA{connectFrom(HOST_A)};
  m_publisher.send(core::makeLogLine(core::LogLevel::INFO, "to A"));
  ASSERT_TRUE(m_receiver->receive().has_value());

  const auto clientB{connectFrom(HOST_B)};
  m_publisher.send(core::makeLogLine(core::LogLevel::INFO, "to B"));

  const std::optional<Received_t> line{receiverB.receive()};
  if (!line)
  {
    FAIL() << "no datagram for B";
  }
  EXPECT_EQ(line->text, "to B");
  EXPECT_TRUE(m_receiver->empty());
}

} // namespace
