/// @file
/// LogPublisher: log lines reach the connected command client, over real sockets.

#include "core/log/log_line.hpp"
#include "proto/log.pb.h"
#include "runtime/command_server.hpp"
#include "runtime/log_publisher.hpp"
#include "runtime/udp_sender.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <pb_decode.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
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

/// A loopback socket address.
///
/// @param[in] host the IPv4 address.
/// @param[in] port the port; 0 picks a free one when bound.
///
/// @return the address.
sockaddr_in addressOf(const char* host, uint16_t port)
{
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  inet_pton(AF_INET, host, &addr.sin_addr);
  return addr;
}

/// A socket bound to a loopback address, closed on destruction.
class Socket
{
public:
  /// @param[in] type `SOCK_STREAM` or `SOCK_DGRAM`.
  /// @param[in] host the IPv4 address to bind.
  /// @param[in] port the port to bind; 0 picks a free one.
  Socket(int type, const char* host, uint16_t port) : m_fd{socket(AF_INET, type, 0)}
  {
    if (m_fd < 0)
    {
      ADD_FAILURE() << "no socket";
      return;
    }
    const sockaddr_in addr{addressOf(host, port)};
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
    EXPECT_EQ(bind(m_fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)), 0);
  }
  Socket(const Socket&) = delete;
  Socket& operator=(const Socket&) = delete;
  Socket(Socket&&) = delete;
  Socket& operator=(Socket&&) = delete;
  ~Socket()
  {
    if (m_fd >= 0)
    {
      close(m_fd);
    }
  }

  /// @return the descriptor.
  [[nodiscard]] int fd() const { return m_fd; }

private:
  int m_fd; ///< Socket descriptor.
};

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
  [[nodiscard]] uint16_t port() const
  {
    sockaddr_in addr{};
    socklen_t len{sizeof(addr)};
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
    EXPECT_EQ(getsockname(m_socket.fd(), reinterpret_cast<sockaddr*>(&addr), &len), 0);
    return ntohs(addr.sin_port);
  }

  /// Waits up to one second for a datagram.
  ///
  /// @return the decoded line, or none if nothing arrived or it does not decode.
  std::optional<Received_t> receive()
  {
    const timeval timeout{.tv_sec = 1, .tv_usec = 0};
    setsockopt(m_socket.fd(), SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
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
    const sockaddr_in addr{addressOf(HOST_A, m_server.port())};
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
    EXPECT_EQ(connect(client->fd(), reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)), 0);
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
