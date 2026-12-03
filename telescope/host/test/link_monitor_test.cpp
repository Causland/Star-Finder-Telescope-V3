/// @file
/// Link monitor: state changes from scripted time and events.

#include "core/link/link_monitor.hpp"

#include <gtest/gtest.h>

namespace
{

using core::LinkMonitor;
using core::LinkState;

constexpr uint64_t TIMEOUT_US = 3'000'000;

TEST(LinkMonitor, StartsDisconnected)
{
  LinkMonitor monitor(TIMEOUT_US);
  EXPECT_EQ(monitor.step(0, {}), LinkState::DISCONNECTED);
}

TEST(LinkMonitor, ConnectIsConnected)
{
  LinkMonitor monitor(TIMEOUT_US);
  EXPECT_EQ(monitor.step(0, {.connected = true}), LinkState::CONNECTED);
  EXPECT_EQ(monitor.connections(), 1U);
}

TEST(LinkMonitor, SilentOnlyAfterTimeout)
{
  LinkMonitor monitor(TIMEOUT_US);
  (void)monitor.step(0, {.connected = true});
  EXPECT_EQ(monitor.step(3'000'000, {}), LinkState::CONNECTED);
  EXPECT_EQ(monitor.step(3'000'001, {}), LinkState::SILENT);
}

TEST(LinkMonitor, CommandRestoresConnected)
{
  LinkMonitor monitor(TIMEOUT_US);
  (void)monitor.step(0, {.connected = true});
  ASSERT_EQ(monitor.step(4'000'000, {}), LinkState::SILENT);
  EXPECT_EQ(monitor.step(5'000'000, {.commandReceived = true}), LinkState::CONNECTED);
  EXPECT_EQ(monitor.step(8'000'000, {}), LinkState::CONNECTED);
  EXPECT_EQ(monitor.step(8'000'001, {}), LinkState::SILENT);
}

TEST(LinkMonitor, DisconnectIsDisconnected)
{
  LinkMonitor monitor(TIMEOUT_US);
  (void)monitor.step(0, {.connected = true});
  EXPECT_EQ(monitor.step(1'000, {.disconnected = true}), LinkState::DISCONNECTED);
  EXPECT_EQ(monitor.step(2'000, {.commandReceived = true}), LinkState::DISCONNECTED);
}

TEST(LinkMonitor, ReplacementInOneStepStaysConnected)
{
  LinkMonitor monitor(TIMEOUT_US);
  (void)monitor.step(0, {.connected = true});
  EXPECT_EQ(monitor.step(5'000'000, {.disconnected = true, .connected = true}),
            LinkState::CONNECTED);
  EXPECT_EQ(monitor.connections(), 2U);
}

} // namespace
