/// @file
/// Tests for runtime::OtaServer over loopback sockets.

#include "fakes/fake_firmware_update_target.hpp"
#include "runtime/ota_server.hpp"
#include "runtime/ota_service.hpp"

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <span>
#include <thread>
#include <vector>

namespace
{

using core::Sha256Digest;
using namespace std::chrono_literals;

constexpr Sha256Digest HASH{1, 2, 3, 4, 5, 6, 7, 8};

/// Image size: several of the server's 4096-byte reads.
constexpr uint32_t IMAGE_SIZE{10'000};

/// Upper bound on any wait in these tests; reaching it is a failure, not a pass.
constexpr auto FAILURE_BOUND{5s};

/// Blocking client socket connected to the server, closed on destruction. Reads time out
/// after `FAILURE_BOUND` so a server that never closes fails the test instead of hanging it.
class Client
{
public:
  /// @param[in] port server port on 127.0.0.1.
  explicit Client(uint16_t port) : m_fd{socket(AF_INET, SOCK_STREAM, 0)}
  {
    timeval timeout{};
    timeout.tv_sec = std::chrono::seconds{FAILURE_BOUND}.count();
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
    EXPECT_EQ(::send(m_fd, bytes.data(), bytes.size(), MSG_NOSIGNAL),
              static_cast<ssize_t>(bytes.size()));
  }

  /// Blocks until the server closes the connection or `FAILURE_BOUND` passes.
  /// @return true if the server closed it (recv returned 0).
  [[nodiscard]] bool closedByServer() const
  {
    std::byte byte{};
    return recv(m_fd, &byte, 1, 0) == 0;
  }

  bool connected{}; ///< Whether `connect` succeeded.

private:
  int m_fd; ///< Socket descriptor.
};

/// A server polled by its own thread, as the OTA task does.
class OtaServerTest : public testing::Test
{
protected:
  void SetUp() override
  {
    target.slotSize = IMAGE_SIZE;
    target.finishHash = HASH;
    ASSERT_TRUE(server.listen(0).has_value());
    m_thread = std::thread{[this]
                           {
                             while (!m_stop)
                             {
                               server.poll(0, 10);
                             }
                           }};
  }

  void TearDown() override
  {
    m_stop = true;
    if (m_thread.joinable())
    {
      m_thread.join();
    }
  }

  /// Wait until `done` holds, polling it.
  ///
  /// @param[in] done the condition.
  ///
  /// @return true if it held within `FAILURE_BOUND`.
  [[nodiscard]] static bool eventually(const std::function<bool()>& done)
  {
    const auto deadline{std::chrono::steady_clock::now() + FAILURE_BOUND};
    while (!done())
    {
      if (std::chrono::steady_clock::now() > deadline)
      {
        return false;
      }
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }

  /// The image the tests send: a byte pattern of `IMAGE_SIZE` bytes.
  [[nodiscard]] static std::vector<std::byte> image()
  {
    std::vector<std::byte> bytes(IMAGE_SIZE);
    for (std::size_t i{0}; i < bytes.size(); ++i)
    {
      bytes[i] = static_cast<std::byte>(i * 7);
    }
    return bytes;
  }

  test::FakeFirmwareUpdateTarget target;
  runtime::OtaService service{target};
  runtime::OtaServer server{service};

private:
  std::atomic<bool> m_stop{false}; ///< Tells the polling thread to exit.
  std::thread m_thread;            ///< Polls the server.
};

TEST_F(OtaServerTest, ListensOnEphemeralPort)
{
  EXPECT_NE(server.port(), 0);
}

TEST_F(OtaServerTest, StreamsImageToSession)
{
  ASSERT_TRUE(service.start(0, IMAGE_SIZE, HASH).has_value());
  const Client client{server.port()};
  ASSERT_TRUE(client.connected);
  const auto bytes{image()};
  client.send(bytes);

  ASSERT_TRUE(eventually([this] { return service.rebootRequested(); }));
  // Activated, so no longer receiving: the server closes the connection.
  EXPECT_TRUE(client.closedByServer());
  EXPECT_EQ(target.written, bytes);
}

TEST_F(OtaServerTest, RefusesClientWhenNotReceiving)
{
  const Client client{server.port()};
  ASSERT_TRUE(client.connected);
  EXPECT_TRUE(client.closedByServer());
}

TEST_F(OtaServerTest, SecondClientIsRefused)
{
  ASSERT_TRUE(service.start(0, IMAGE_SIZE, HASH).has_value());
  const Client first{server.port()};
  ASSERT_TRUE(first.connected);
  const auto bytes{image()};
  const std::span<const std::byte> all{bytes};
  first.send(all.first(100));
  ASSERT_TRUE(eventually([this] { return service.snapshot().bytesReceived == 100; }));

  const Client second{server.port()};
  ASSERT_TRUE(second.connected);
  EXPECT_TRUE(second.closedByServer());

  first.send(all.subspan(100));
  EXPECT_TRUE(eventually([this] { return service.rebootRequested(); }));
  EXPECT_EQ(target.written, bytes);
}

TEST_F(OtaServerTest, ClosesClientWhenSessionFails)
{
  target.writeOk = false;
  ASSERT_TRUE(service.start(0, IMAGE_SIZE, HASH).has_value());
  const Client client{server.port()};
  ASSERT_TRUE(client.connected);
  const auto bytes{image()};
  client.send(std::span<const std::byte>{bytes}.first(100));
  EXPECT_TRUE(client.closedByServer());
  EXPECT_FALSE(service.accepting());
}

} // namespace
