#include "runtime/command_server.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cstddef>

namespace
{

/// Blocking client socket connected to the server, closed on destruction.
class Client
{
public:
  /// @param[in] port server port on 127.0.0.1.
  explicit Client(uint16_t port) : m_fd{socket(AF_INET, SOCK_STREAM, 0)}
  {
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
  void send(std::span<const std::byte> bytes) const
  {
    EXPECT_EQ(::send(m_fd, bytes.data(), bytes.size(), 0), static_cast<ssize_t>(bytes.size()));
  }
  /// Reads up to `buffer.size()` bytes, blocking.
  ///
  /// @param[out] buffer the buffer to fill from its start.
  [[nodiscard]] ssize_t read(std::span<std::byte> buffer) const
  {
    return recv(m_fd, buffer.data(), buffer.size(), 0);
  }

  bool connected{}; ///< Whether `connect` succeeded.

private:
  int m_fd; ///< Socket descriptor.
};

/// A listening server on a free loopback port.
class CommandServerTest : public ::testing::Test
{
protected:
  void SetUp() override { ASSERT_TRUE(m_server.listen(0).has_value()); }

  /// Waits (bounded) until a connection is pending and accepts it.
  [[nodiscard]] bool accept()
  {
    for (int i{0}; i < 20; ++i)
    {
      m_server.wait(100);
      if (m_server.acceptPending())
      {
        return true;
      }
    }
    return false;
  }

  /// Receives into `out` once data arrives (bounded wait); none if the client closed.
  ///
  /// @param[out] out the buffer to fill from its start.
  [[nodiscard]] std::optional<std::size_t> receiveSome(std::span<std::byte> out)
  {
    for (int i{0}; i < 20; ++i)
    {
      m_server.wait(100);
      const auto n{m_server.receive(out)};
      if (!n.has_value() || *n > 0)
      {
        return n;
      }
    }
    return std::size_t{0};
  }

  runtime::CommandServer m_server; ///< Server under test.
};

constexpr std::array<std::byte, 3> THREE{std::byte{1}, std::byte{2}, std::byte{3}};
constexpr std::array<std::byte, 5> FIVE{std::byte{9}, std::byte{8}, std::byte{7}, std::byte{6},
                                        std::byte{5}};

TEST_F(CommandServerTest, AcceptsClientAndReceivesBytes)
{
  ASSERT_NE(m_server.port(), 0);
  const Client client{m_server.port()};
  ASSERT_TRUE(client.connected);
  client.send(THREE);
  ASSERT_TRUE(accept());
  std::array<std::byte, 16> buf{};
  const auto n{receiveSome(buf)};
  ASSERT_EQ(n, std::optional<std::size_t>{3});
  EXPECT_EQ(buf[0], std::byte{1});
  EXPECT_EQ(buf[2], std::byte{3});
}

TEST_F(CommandServerTest, NewConnectionReplacesOldOne)
{
  const Client first{m_server.port()};
  ASSERT_TRUE(accept());
  const Client second{m_server.port()};
  ASSERT_TRUE(accept());
  std::array<std::byte, 4> buf{};
  EXPECT_EQ(first.read(buf), 0); // EOF
  second.send(THREE);
  const auto n{receiveSome(buf)};
  EXPECT_EQ(n, std::optional<std::size_t>{3});
}

TEST_F(CommandServerTest, ReceiveReportsCloseWhenClientCloses)
{
  {
    const Client client{m_server.port()};
    ASSERT_TRUE(accept());
  }
  std::array<std::byte, 4> buf{};
  EXPECT_FALSE(receiveSome(buf).has_value());
  EXPECT_FALSE(m_server.hasClient());
}

TEST_F(CommandServerTest, QueuedOutputReachesClient)
{
  const Client client{m_server.port()};
  ASSERT_TRUE(accept());
  m_server.queue(FIVE);
  EXPECT_TRUE(m_server.sending());
  m_server.flush();
  EXPECT_FALSE(m_server.sending());
  std::array<std::byte, 8> buf{};
  ASSERT_EQ(client.read(buf), 5);
  EXPECT_EQ(buf[0], std::byte{9});
  EXPECT_EQ(buf[4], std::byte{5});
}

TEST_F(CommandServerTest, ReceiveIntoEmptyBufferKeepsClient)
{
  const Client client{m_server.port()};
  ASSERT_TRUE(accept());
  EXPECT_EQ(m_server.receive(std::span<std::byte>{}), std::optional<std::size_t>{0});
  EXPECT_TRUE(m_server.hasClient());
}

TEST_F(CommandServerTest, ClientAddressIsLoopback)
{
  EXPECT_FALSE(m_server.clientAddress().has_value());
  const Client client{m_server.port()};
  ASSERT_TRUE(accept());
  EXPECT_EQ(m_server.clientAddress(), 0x7F000001U);
}

TEST_F(CommandServerTest, CountsBytesInAndOut)
{
  const Client client{m_server.port()};
  ASSERT_TRUE(accept());
  client.send(THREE);
  std::array<std::byte, 8> buf{};
  ASSERT_EQ(receiveSome(buf), std::optional<std::size_t>{3});
  m_server.queue(FIVE);
  m_server.flush();
  EXPECT_EQ(m_server.bytesIn(), 3U);
  EXPECT_EQ(m_server.bytesOut(), 5U);
}

} // namespace
