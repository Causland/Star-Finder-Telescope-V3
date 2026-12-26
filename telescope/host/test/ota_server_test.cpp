/// @file
/// Tests for runtime::OtaServer over loopback sockets.

#include "fakes/fake_firmware_update_target.hpp"
#include "loopback_socket.hpp"
#include "runtime/ota_server.hpp"
#include "runtime/ota_service.hpp"

#include <gtest/gtest.h>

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

using Client = test::TcpClient;
using test::FAILURE_BOUND;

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
