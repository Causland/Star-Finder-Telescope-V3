/// @file
/// Tests for runtime::CaptureServer over loopback sockets.

#include "core/camera/camera_service.hpp"
#include "fakes/fake_camera_sensor.hpp"
#include "loopback_socket.hpp"
#include "runtime/capture_server.hpp"
#include "runtime/udp_sender.hpp"

#include <gtest/gtest.h>
#include <sys/socket.h>
#include <sys/time.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <thread>
#include <vector>

namespace
{

using namespace std::chrono_literals;

using Client = test::TcpClient;
using test::FAILURE_BOUND;

/// 127.0.0.1 in host byte order.
constexpr uint32_t LOOPBACK{0x7F00'0001};

/// A UDP socket on a free loopback port.
class Receiver
{
public:
  /// Receive one datagram, or nothing within `timeout`.
  ///
  /// @param[in] timeout the longest wait.
  [[nodiscard]] std::vector<uint8_t> receive(std::chrono::milliseconds timeout) const
  {
    m_socket.setReadTimeout(timeout);
    std::vector<uint8_t> bytes(2048);
    const ssize_t n{recv(m_socket.fd(), bytes.data(), bytes.size(), 0)};
    bytes.resize(n > 0 ? static_cast<std::size_t>(n) : 0);
    return bytes;
  }

  /// @return the bound port.
  [[nodiscard]] uint16_t port() const { return m_socket.port(); }

private:
  test::Socket m_socket{SOCK_DGRAM}; ///< Bound UDP socket.
};

/// Call `done` until it holds.
///
/// @param[in] done the condition.
///
/// @return true if it held within `FAILURE_BOUND`.
[[nodiscard]] bool eventually(const std::function<bool()>& done)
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

/// A byte pattern of `count` bytes.
///
/// @param[in] count the number of bytes.
[[nodiscard]] std::vector<std::byte> pattern(std::size_t count)
{
  std::vector<std::byte> bytes(count);
  for (std::size_t i{0}; i < bytes.size(); ++i)
  {
    bytes[i] = static_cast<std::byte>(i * 7);
  }
  return bytes;
}

class CaptureServerTest : public testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(sender.open().has_value());
    ASSERT_TRUE(server.listen(0).has_value());
  }

  Receiver receiver; ///< Stands in for the ground station's live-view port.
  runtime::UdpSender sender;
  runtime::CaptureServer server{sender, receiver.port()};
};

TEST_F(CaptureServerTest, EphemeralPortIsReported)
{
  EXPECT_NE(server.port(), 0);
  const Client client{server.port()};
  EXPECT_TRUE(client.connected);
}

TEST_F(CaptureServerTest, PortsAreTheDefaults)
{
  // cppcheck-suppress knownConditionTrueFalse ; the test pins the constant.
  EXPECT_EQ(runtime::CAPTURE_PORT, 8006);
  // cppcheck-suppress knownConditionTrueFalse ; the test pins the constant.
  EXPECT_EQ(runtime::LIVE_VIEW_PORT, 8005);
}

TEST(CaptureServer, LinkCallsFailBeforeListen)
{
  runtime::UdpSender sender;
  runtime::CaptureServer server{sender, runtime::LIVE_VIEW_PORT};
  EXPECT_EQ(server.port(), 0);
  EXPECT_FALSE(server.captureListening(1));
  EXPECT_FALSE(server.captureConnected());
  EXPECT_FALSE(server.sendCapture(pattern(4)).has_value());
  server.refuseCaptureClients();
  server.closeCapture();
}

TEST_F(CaptureServerTest, ArmedServerAcceptsOneClientAndStreams)
{
  ASSERT_TRUE(server.captureListening(1));
  const Client client{server.port()};
  ASSERT_TRUE(client.connected);
  ASSERT_TRUE(eventually([this] { return server.captureConnected(); }));

  const Client second{server.port()}; // a second client is refused while one is held
  EXPECT_TRUE(server.captureConnected());
  EXPECT_TRUE(second.closedByServer());

  // More than the socket buffers hold, so `sendCapture` takes part or none of some pieces
  // and the rest is offered again, as the camera service does across steps.
  const std::vector<std::byte> photo{pattern(4 * 1024 * 1024)};
  std::vector<std::byte> received;
  std::thread reader{[&] { received = client.receive(photo.size()); }};
  const auto deadline{std::chrono::steady_clock::now() + FAILURE_BOUND};
  std::size_t offset{0};
  bool lost{false};
  while (offset < photo.size() && !lost && std::chrono::steady_clock::now() < deadline)
  {
    const std::size_t piece{std::min<std::size_t>(4096, photo.size() - offset)};
    const std::optional<std::size_t> taken{
        server.sendCapture(std::span{photo}.subspan(offset, piece))};
    lost = !taken.has_value();
    offset += taken.value_or(0);
    if (taken == 0U)
    {
      std::this_thread::sleep_for(1ms); // the next camera step
    }
  }
  reader.join();
  EXPECT_FALSE(lost);
  EXPECT_EQ(offset, photo.size());
  EXPECT_EQ(received, photo);

  server.closeCapture();
  EXPECT_TRUE(client.closedByServer());
  EXPECT_FALSE(server.captureConnected());
}

TEST_F(CaptureServerTest, ClientBetweenPhotosIsRefused)
{
  const Client client{server.port()};
  ASSERT_TRUE(client.connected);
  server.refuseCaptureClients();
  EXPECT_TRUE(client.closedByServer());
}

TEST_F(CaptureServerTest, ClientLeftOverWhenACaptureEndsIsRefused)
{
  ASSERT_TRUE(server.captureListening(1));
  const Client client{server.port()};
  ASSERT_TRUE(client.connected);
  server.closeCapture(); // e.g. the connect timeout passed just before the client got through
  EXPECT_TRUE(client.closedByServer());

  ASSERT_TRUE(server.captureListening(2)); // the next photo does not take the stale client
  EXPECT_FALSE(server.captureConnected());
}

TEST_F(CaptureServerTest, ClientTooLateForOnePhotoDoesNotTakeTheNext)
{
  test::FakeCameraSensor sensor;
  core::CameraService service{sensor};
  const Client late{server.port()}; // e.g. its photo already timed out
  ASSERT_TRUE(late.connected);
  service.step(0, false, server); // idle
  EXPECT_TRUE(late.closedByServer());

  ASSERT_TRUE(service.capture(1).has_value());
  const Client client{server.port()};
  ASSERT_TRUE(client.connected);
  EXPECT_TRUE(eventually(
      [&]
      {
        service.step(2, false, server);
        return service.snapshot().state == core::CameraState::IDLE;
      }));
  EXPECT_EQ(service.snapshot().photosFailed, 0U);
  EXPECT_EQ(client.receive(1).size(), 1U);
}

TEST_F(CaptureServerTest, ClientConnectingBeforeArmIsAccepted)
{
  // The ground station connects as soon as it has the reply, which can be before the camera
  // task's next step arms the server.
  const Client client{server.port()};
  ASSERT_TRUE(client.connected);
  ASSERT_TRUE(server.captureListening(1));
  ASSERT_TRUE(eventually([this] { return server.captureConnected(); }));
  const std::vector<std::byte> bytes{pattern(100)};
  ASSERT_EQ(server.sendCapture(bytes), bytes.size());
  EXPECT_EQ(client.receive(bytes.size()), bytes);
}

TEST_F(CaptureServerTest, ClientHangupMakesSendFail)
{
  ASSERT_TRUE(server.captureListening(1));
  Client client{server.port()};
  ASSERT_TRUE(eventually([this] { return server.captureConnected(); }));
  client.hangUp();

  // The first send after a hang-up may still be buffered; a later one fails.
  const std::vector<std::byte> bytes{pattern(4096)};
  EXPECT_TRUE(eventually([&] { return !server.sendCapture(bytes).has_value(); }));
}

TEST_F(CaptureServerTest, ClientThatStopsReadingNeverBlocksSend)
{
  ASSERT_TRUE(server.captureListening(1));
  const Client client{server.port()}; // never reads
  ASSERT_TRUE(eventually([this] { return server.captureConnected(); }));

  // Fill the socket buffers; each call returns at once, and finally takes nothing.
  constexpr auto PROMPT{50ms};
  const std::vector<std::byte> bytes{pattern(4096)};
  std::optional<std::size_t> taken{bytes.size()};
  for (int i{0}; i < 100'000 && taken.has_value() && *taken > 0; ++i)
  {
    const auto start{std::chrono::steady_clock::now()};
    taken = server.sendCapture(bytes);
    ASSERT_LT(std::chrono::steady_clock::now() - start, PROMPT) << "call " << i;
  }
  ASSERT_TRUE(taken.has_value()) << "a full buffer is not a lost connection";
  EXPECT_EQ(*taken, 0U);
  EXPECT_TRUE(server.captureConnected());
}

TEST_F(CaptureServerTest, LiveViewGoesToTheCommandClientAddress)
{
  server.setLiveViewAddress(LOOPBACK);
  const std::vector<uint8_t> datagram{1, 2, 3, 4};
  server.sendLiveView(datagram);
  EXPECT_EQ(receiver.receive(FAILURE_BOUND), datagram);
}

TEST_F(CaptureServerTest, LiveViewIsNotSentWithoutACommandClient)
{
  const std::vector<uint8_t> datagram{1, 2, 3, 4};
  server.sendLiveView(datagram); // no address yet
  server.setLiveViewAddress(LOOPBACK);
  server.setLiveViewAddress(std::nullopt); // the client disconnected
  server.sendLiveView(datagram);
  EXPECT_EQ(sender.bytesOut(), 0U);
}

TEST_F(CaptureServerTest, LiveViewPortZeroTurnsLiveViewOff)
{
  runtime::CaptureServer off{sender, 0};
  off.setLiveViewAddress(LOOPBACK);
  off.sendLiveView(std::vector<uint8_t>{1, 2, 3, 4});
  EXPECT_EQ(sender.bytesOut(), 0U);
}

} // namespace
