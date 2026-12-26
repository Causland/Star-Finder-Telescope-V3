/// @file
/// Event logger: detection from snapshots, ordering, overflow and line format.

#include "core/log/event_logger.hpp"

#include <gtest/gtest.h>

#include <array>
#include <string>
#include <vector>

namespace
{

using core::AxisId;
using core::ControlSnapshot_t;
using core::EventKind;
using core::EventRecord_t;
using core::FaultKind;
using core::LinkState;
using core::Mode;
using core::NetworkEventDetector;
using core::TickEventDetector;

template <typename Detector>
std::vector<EventRecord_t> drainAll(Detector& detector)
{
  std::array<EventRecord_t, 64> buffer{};
  const std::size_t count{detector.drain(buffer)};
  return {buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(count)};
}

std::string text(const EventRecord_t& record)
{
  const core::LogLine_t line{core::formatEvent(record)};
  return {line.text.data(), line.length};
}

ControlSnapshot_t snap(uint64_t nowUs, Mode mode = Mode::HOLD)
{
  ControlSnapshot_t snapshot{};
  snapshot.nowUs = nowUs;
  snapshot.supervisor.mode = mode;
  snapshot.imu.plausible = true;
  return snapshot;
}

/// Observe a baseline snapshot and discard the initial-mode record.
///
/// @param[in,out] detector the detector.
void prime(TickEventDetector& detector)
{
  detector.observe(snap(0));
  (void)drainAll(detector);
}

TEST(EventLogger, FirstObserveRecordsNothingButInitialMode)
{
  TickEventDetector detector;
  ControlSnapshot_t first{snap(5000)};
  first.axes[core::EL].limitLow = true;
  first.imu.plausible = false;
  first.overruns = 3;
  detector.observe(first);
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(events[0].kind, EventKind::MODE_CHANGED);
  EXPECT_EQ(text(events[0]), "I (5) event: mode Hold");
}

TEST(EventLogger, NoChangeNoRecord)
{
  TickEventDetector detector;
  prime(detector);
  detector.observe(snap(1000));
  detector.observe(snap(2000));
  EXPECT_TRUE(drainAll(detector).empty());
}

TEST(EventLogger, ModeChange)
{
  TickEventDetector detector;
  prime(detector);
  detector.observe(snap(12'345'000, Mode::TRAJECTORY));
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(core::formatEvent(events[0]).level, core::LogLevel::INFO);
  EXPECT_EQ(text(events[0]), "I (12345) event: mode Trajectory");
}

TEST(EventLogger, FaultRaisedIsErrorAndNamesReasonAndAxis)
{
  TickEventDetector detector;
  prime(detector);
  ControlSnapshot_t fault{snap(2000, Mode::FAULT)};
  fault.supervisor.faultReason = core::FaultReason_t{FaultKind::FEEDBACK_LOST, AxisId::EL};
  detector.observe(fault);
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(text(events[0]), "I (2) event: mode Fault");
  EXPECT_EQ(core::formatEvent(events[1]).level, core::LogLevel::ERROR);
  EXPECT_EQ(text(events[1]), "E (2) event: fault raised: feedback lost on EL");
}

TEST(EventLogger, FaultWithoutAxis)
{
  TickEventDetector detector;
  prime(detector);
  ControlSnapshot_t fault{snap(2000, Mode::FAULT)};
  fault.supervisor.faultReason = core::FaultReason_t{FaultKind::IMU_IMPLAUSIBLE, std::nullopt};
  detector.observe(fault);
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(text(events[1]), "E (2) event: fault raised: IMU implausible");
}

TEST(EventLogger, FaultClearedIsInfo)
{
  TickEventDetector detector;
  prime(detector);
  ControlSnapshot_t fault{snap(1000, Mode::FAULT)};
  fault.supervisor.faultReason = core::FaultReason_t{FaultKind::LIMIT_SWITCH_STUCK, AxisId::FOCUS};
  detector.observe(fault);
  (void)drainAll(detector);
  detector.observe(snap(4000));
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(text(events[0]), "I (4) event: mode Hold");
  EXPECT_EQ(core::formatEvent(events[1]).level, core::LogLevel::INFO);
  EXPECT_EQ(text(events[1]), "I (4) event: fault cleared");
}

TEST(EventLogger, FaultRaisedAndClearedBetweenDrainsBothArriveInOrder)
{
  TickEventDetector detector;
  prime(detector);
  ControlSnapshot_t fault{snap(1000, Mode::FAULT)};
  fault.supervisor.faultReason = core::FaultReason_t{FaultKind::FEEDBACK_LOST, AxisId::AZ};
  detector.observe(fault);
  detector.observe(snap(2000));
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 4U);
  EXPECT_EQ(events[0].kind, EventKind::MODE_CHANGED);
  EXPECT_EQ(events[1].kind, EventKind::FAULT_RAISED);
  EXPECT_EQ(events[2].kind, EventKind::MODE_CHANGED);
  EXPECT_EQ(events[3].kind, EventKind::FAULT_CLEARED);
  EXPECT_LT(events[1].nowUs, events[3].nowUs);
}

TEST(EventLogger, LimitHitAndReleased)
{
  TickEventDetector detector;
  prime(detector);
  ControlSnapshot_t hit{snap(1000)};
  hit.axes[core::EL].limitHigh = true;
  detector.observe(hit);
  detector.observe(snap(2'000'000));
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(core::formatEvent(events[0]).level, core::LogLevel::WARN);
  EXPECT_EQ(text(events[0]), "W (1) event: limit hit: EL high");
  EXPECT_EQ(core::formatEvent(events[1]).level, core::LogLevel::INFO);
  EXPECT_EQ(text(events[1]), "I (2000) event: limit released: EL high");
}

TEST(EventLogger, ChatteringLimitIsRateLimitedAndSettledStateLogged)
{
  TickEventDetector detector;
  prime(detector);
  // Toggle EL high every 1 ms tick for 3 s, ending released (even count of ticks).
  bool active{};
  uint64_t nowUs{0};
  for (int tick{}; tick < 3000; ++tick)
  {
    nowUs += 1000;
    active = !active;
    ControlSnapshot_t snapshot{snap(nowUs)};
    snapshot.axes[core::EL].limitHigh = active;
    detector.observe(snapshot);
  }
  // Chatter stops with the switch held active.
  ControlSnapshot_t held{snap(nowUs)};
  held.axes[core::EL].limitHigh = true;
  for (int tick{}; tick < 1500; ++tick)
  {
    held.nowUs += 1000;
    detector.observe(held);
  }
  EXPECT_EQ(detector.dropped(), 0U);
  const auto events{drainAll(detector)};
  EXPECT_LE(events.size(), 5U);
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.back().kind, EventKind::LIMIT_HIT); // settled state reported
  EXPECT_NE(text(events.back()).find("limit hit: EL high"), std::string::npos);
  EXPECT_NE(text(events[1]).find("changes suppressed"), std::string::npos);
}

TEST(EventLogger, ChatterEventsCountAtMostFourInThreeSeconds)
{
  TickEventDetector detector;
  prime(detector);
  bool active{};
  for (int tick{1}; tick <= 3000; ++tick)
  {
    active = !active;
    ControlSnapshot_t snapshot{snap(1000ULL * static_cast<uint64_t>(tick))};
    snapshot.axes[core::AZ].limitLow = active;
    detector.observe(snapshot);
  }
  EXPECT_LE(drainAll(detector).size(), 4U);
}

TEST(EventLogger, FaultRaisedMidChatterIsStillRecorded)
{
  TickEventDetector detector;
  prime(detector);
  bool active{};
  for (int tick{1}; tick <= 2000; ++tick)
  {
    active = !active;
    ControlSnapshot_t snapshot{snap(1000ULL * static_cast<uint64_t>(tick))};
    snapshot.axes[core::EL].limitLow = active;
    snapshot.imu.plausible = active;
    if (tick >= 1500)
    {
      snapshot.supervisor.mode = Mode::FAULT;
      snapshot.supervisor.faultReason = core::FaultReason_t{FaultKind::FEEDBACK_LOST, AxisId::EL};
    }
    detector.observe(snapshot);
  }
  EXPECT_EQ(detector.dropped(), 0U);
  bool raised{};
  for (const auto& event : drainAll(detector))
  {
    raised = raised || event.kind == EventKind::FAULT_RAISED;
  }
  EXPECT_TRUE(raised);
}

TEST(EventLogger, LimitLowOnFocus)
{
  TickEventDetector detector;
  prime(detector);
  ControlSnapshot_t hit{snap(1000)};
  hit.axes[core::FOCUS].limitLow = true;
  detector.observe(hit);
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(text(events[0]), "W (1) event: limit hit: FOCUS low");
}

TEST(EventLogger, ImuImplausibleThenPlausible)
{
  TickEventDetector detector;
  prime(detector);
  ControlSnapshot_t bad{snap(1000)};
  bad.imu.plausible = false;
  detector.observe(bad);
  detector.observe(snap(2'000'000));
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(text(events[0]), "W (1) event: IMU implausible");
  EXPECT_EQ(text(events[1]), "I (2000) event: IMU plausible");
}

TEST(EventLogger, OverrunsIncreasingIsWarnAndRateLimited)
{
  TickEventDetector detector;
  prime(detector);
  ControlSnapshot_t over{snap(1'000'000)};
  over.overruns = 1;
  detector.observe(over);
  over.nowUs = 1'500'000;
  over.overruns = 4;
  detector.observe(over); // within the interval: held back
  over.nowUs = 2'100'000;
  over.overruns = 5;
  detector.observe(over);
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(core::formatEvent(events[0]).level, core::LogLevel::WARN);
  EXPECT_EQ(text(events[0]), "W (1000) event: control overruns: 1 total");
  EXPECT_EQ(text(events[1]), "W (2100) event: control overruns: 5 total");
}

TEST(EventLogger, RingOverflowDropsOldestAndCounts)
{
  TickEventDetector detector;
  prime(detector);
  // Alternate modes: each observe records one event.
  const std::size_t total{core::EVENT_RING_CAPACITY + 10};
  for (std::size_t i{}; i < total; ++i)
  {
    detector.observe(snap(1000 * (i + 1), (i % 2 == 0) ? Mode::MANUAL : Mode::HOLD));
  }
  EXPECT_EQ(detector.dropped(), 10U);
  std::array<EventRecord_t, 64> buffer{};
  const std::size_t count{detector.drain(buffer)};
  ASSERT_EQ(count, core::EVENT_RING_CAPACITY);
  EXPECT_EQ(buffer[0].nowUs, 11'000U); // the 11th event is the oldest kept
  EXPECT_EQ(buffer[count - 1].nowUs, 1000 * total);
}

TEST(EventLogger, DrainHonoursOutputSize)
{
  TickEventDetector detector;
  prime(detector);
  detector.observe(snap(1000, Mode::MANUAL));
  detector.observe(snap(2000, Mode::HOLD));
  detector.observe(snap(3000, Mode::MANUAL));
  std::array<EventRecord_t, 2> small{};
  EXPECT_EQ(detector.drain(small), 2U);
  EXPECT_EQ(small[1].nowUs, 2000U);
  EXPECT_EQ(detector.drain(small), 1U);
  EXPECT_EQ(small[0].nowUs, 3000U);
}

TEST(EventLogger, LinkConnectedAndSilent)
{
  NetworkEventDetector detector;
  detector.observe(1000, LinkState::DISCONNECTED, std::nullopt);
  detector.observe(2000, LinkState::CONNECTED, std::nullopt);
  detector.observe(3000, LinkState::CONNECTED, std::nullopt);
  detector.observe(4000, LinkState::SILENT, std::nullopt);
  detector.observe(5000, LinkState::CONNECTED, std::nullopt);
  detector.observe(6000, LinkState::DISCONNECTED, std::nullopt);
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 3U);
  EXPECT_EQ(core::formatEvent(events[0]).level, core::LogLevel::INFO);
  EXPECT_EQ(text(events[0]), "I (2) event: link connected");
  EXPECT_EQ(core::formatEvent(events[1]).level, core::LogLevel::WARN);
  EXPECT_EQ(text(events[1]), "W (4) event: link silent");
  EXPECT_EQ(text(events[2]), "I (5) event: link connected");
}

TEST(EventLogger, GpsFixLostAndRegainedAfterSilentBaseline)
{
  NetworkEventDetector detector;
  const std::optional<core::GpsFix_t> fix{core::GpsFix_t{}};
  detector.observe(1000, LinkState::DISCONNECTED, std::nullopt); // no fix at boot: no event
  detector.observe(2000, LinkState::DISCONNECTED, fix);
  detector.observe(3000, LinkState::DISCONNECTED, fix);
  detector.observe(4000, LinkState::DISCONNECTED, std::nullopt);
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(text(events[0]), "I (2) event: GPS fix regained");
  EXPECT_EQ(core::formatEvent(events[1]).level, core::LogLevel::WARN);
  EXPECT_EQ(text(events[1]), "W (4) event: GPS fix lost");
}

TEST(EventLogger, NetworkEventsDropTheOldestWhenFull)
{
  NetworkEventDetector detector;
  detector.observe(0, LinkState::DISCONNECTED, std::nullopt); // baseline: no fix
  uint64_t nowUs{};
  bool fixed{};
  const auto toggleFix{[&]
                       {
                         nowUs += 1000;
                         fixed = !fixed;
                         detector.observe(nowUs, LinkState::DISCONNECTED,
                                          fixed ? std::optional{core::GpsFix_t{}} : std::nullopt);
                       }};
  for (std::size_t i{}; i < 5; ++i)
  {
    toggleFix();
  }
  ASSERT_EQ(drainAll(detector).size(), 5U); // the queue no longer starts at its first slot
  for (std::size_t i{}; i < core::EVENT_RING_CAPACITY + 3; ++i)
  {
    toggleFix();
  }
  EXPECT_EQ(detector.dropped(), 3U);
  std::array<EventRecord_t, core::EVENT_RING_CAPACITY + 1> events{};
  ASSERT_EQ(detector.drain(events), core::EVENT_RING_CAPACITY);
  EXPECT_EQ(events.front().nowUs, 9000U); // 5 drained, 3 dropped
  EXPECT_EQ(events.at(core::EVENT_RING_CAPACITY - 1).nowUs, nowUs);
}

TEST(EventLogger, BootConfigFollowsEveryLinkConnected)
{
  NetworkEventDetector detector;
  detector.bootConfig(core::ConfigSnapshot_t{core::ConfigSource::STORED, false});
  detector.observe(2000, LinkState::DISCONNECTED, std::nullopt);
  EXPECT_TRUE(drainAll(detector).empty()); // nothing at boot: no client yet
  detector.observe(3'000'000, LinkState::CONNECTED, std::nullopt);
  auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(text(events[0]), "I (3000) event: link connected");
  EXPECT_EQ(text(events[1]), "I (3000) event: config from storage");
  detector.observe(4'000'000, LinkState::DISCONNECTED, std::nullopt);
  detector.observe(5'000'000, LinkState::CONNECTED, std::nullopt);
  events = drainAll(detector);
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(text(events[0]), "I (5000) event: link connected");
  EXPECT_EQ(text(events[1]), "I (5000) event: config from storage");
}

TEST(EventLogger, BootConfigOnDefaultsIsAWarning)
{
  NetworkEventDetector detector;
  detector.bootConfig(core::ConfigSnapshot_t{core::ConfigSource::INVALID, false});
  detector.observe(2'000'000, LinkState::CONNECTED, std::nullopt);
  const auto events{drainAll(detector)};
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(core::formatEvent(events[1]).level, core::LogLevel::WARN);
  EXPECT_EQ(text(events[1]), "W (2000) event: config on defaults: INVALID");
}

TEST(EventLogger, NoBootConfigLineWithoutBootConfig)
{
  NetworkEventDetector detector;
  detector.observe(2'000'000, LinkState::CONNECTED, std::nullopt);
  EXPECT_EQ(drainAll(detector).size(), 1U);
}

TEST(EventLogger, FormatTakesMillisecondsFromMicroseconds)
{
  EventRecord_t record{};
  record.nowUs = 1'999'999;
  record.kind = EventKind::LINK_CONNECTED;
  EXPECT_EQ(text(record), "I (1999) event: link connected");
}

} // namespace
