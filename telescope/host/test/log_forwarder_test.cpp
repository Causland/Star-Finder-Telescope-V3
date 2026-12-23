/// @file
/// Log forwarder: queueing, fire-and-forget delivery, filtering and line construction.

#include "core/log/log_forwarder.hpp"
#include "fakes/fake_log_source.hpp"

#include <gtest/gtest.h>

#include <string>
#include <string_view>
#include <vector>

namespace
{

using core::LinkState;
using core::LogForwarder;
using core::LogLevel;
using core::LogLine_t;
using core::makeLogLine;

/// Records the text of every line sent.
class RecordingSink final : public core::LogSink
{
public:
  void send(const LogLine_t& line) override
  {
    texts.emplace_back(line.text.data(), line.length);
    levels.push_back(line.level);
  }

  std::vector<std::string> texts; ///< Sent texts, in order.
  std::vector<LogLevel> levels;   ///< Sent levels, in order.
};

LogLine_t line(std::string_view text, LogLevel level = LogLevel::INFO)
{
  return makeLogLine(level, text);
}

TEST(LogForwarder, QueueOverflowDropsOldestAndCountsIt)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 16);
  RecordingSink sink;
  forwarder.step(LinkState::CONNECTED, sink);
  for (int i = 0; i < 200; ++i)
  {
    forwarder.push(line(std::to_string(i)));
  }
  EXPECT_EQ(forwarder.depth(), core::LOG_QUEUE_LINES);
  EXPECT_EQ(forwarder.dropped(), 136U);
  for (int step = 0; step < 4; ++step)
  {
    forwarder.step(LinkState::CONNECTED, sink);
  }
  ASSERT_EQ(sink.texts.size(), 64U);
  for (std::size_t i = 0; i < 64; ++i)
  {
    EXPECT_EQ(sink.texts[i], std::to_string(136 + i));
  }
  EXPECT_EQ(forwarder.depth(), 0U);
}

TEST(LogForwarder, DiscardsWithoutClient)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 16);
  RecordingSink sink;
  forwarder.step(LinkState::CONNECTED, sink);
  source.add(line("from source"));
  forwarder.push(line("pushed"));
  forwarder.step(LinkState::DISCONNECTED, sink);
  EXPECT_TRUE(sink.texts.empty());
  EXPECT_EQ(forwarder.depth(), 0U);
  EXPECT_EQ(forwarder.dropped(), 0U);
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_TRUE(sink.texts.empty());
}

TEST(LogForwarder, PushedBeforeFirstConnectedStepIsSent)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 16);
  RecordingSink sink;
  forwarder.push(line("link connected"));
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_EQ(sink.texts, (std::vector<std::string>{"link connected"}));
}

TEST(LogForwarder, SendsWhileSilent)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 16);
  RecordingSink sink;
  forwarder.step(LinkState::SILENT, sink);
  forwarder.push(line("hello"));
  forwarder.step(LinkState::SILENT, sink);
  ASSERT_EQ(sink.texts.size(), 1U);
  EXPECT_EQ(sink.texts[0], "hello");
}

TEST(LogForwarder, HonoursLinesPerStep)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 3);
  RecordingSink sink;
  forwarder.step(LinkState::CONNECTED, sink);
  for (int i = 0; i < 7; ++i)
  {
    forwarder.push(line(std::to_string(i)));
  }
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_EQ(sink.texts.size(), 3U);
  EXPECT_EQ(forwarder.depth(), 4U);
  forwarder.step(LinkState::CONNECTED, sink);
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_EQ(sink.texts.size(), 7U);
}

TEST(LogForwarder, FiltersBelowMinLevel)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::WARN, 16);
  RecordingSink sink;
  forwarder.step(LinkState::CONNECTED, sink);
  forwarder.push(line("e", LogLevel::ERROR));
  forwarder.push(line("w", LogLevel::WARN));
  forwarder.push(line("i", LogLevel::INFO));
  source.add(line("d", LogLevel::DEBUG));
  source.add(line("w2", LogLevel::WARN));
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_EQ(sink.texts, (std::vector<std::string>{"e", "w", "w2"}));
  EXPECT_EQ(forwarder.dropped(), 0U);
}

TEST(LogLine, TruncationAndNewline)
{
  const auto exact = makeLogLine(LogLevel::INFO, std::string(199, 'a'));
  EXPECT_EQ(exact.length, 199U);
  EXPECT_FALSE(exact.truncated);
  const auto over = makeLogLine(LogLevel::INFO, std::string(200, 'a'));
  EXPECT_EQ(over.length, 199U);
  EXPECT_TRUE(over.truncated);
  const auto huge = makeLogLine(LogLevel::INFO, std::string(1000, 'a'));
  EXPECT_EQ(huge.length, 199U);
  EXPECT_TRUE(huge.truncated);
  const auto nl = makeLogLine(LogLevel::INFO, "abc\n");
  EXPECT_EQ(std::string_view(nl.text.data(), nl.length), "abc");
  EXPECT_FALSE(nl.truncated);
  const auto crlf = makeLogLine(LogLevel::INFO, "abc\r\n");
  EXPECT_EQ(crlf.length, 3U);
  const auto exactNl = makeLogLine(LogLevel::INFO, std::string(199, 'a') + "\n");
  EXPECT_EQ(exactNl.length, 199U);
  EXPECT_FALSE(exactNl.truncated);
}

TEST(LogLine, TruncationKeepsUtf8Whole)
{
  // 198 ASCII bytes then a 3-byte character straddling byte 199.
  const auto cut = makeLogLine(LogLevel::INFO, std::string(198, 'a') + "\xE2\x82\xAC");
  EXPECT_EQ(cut.length, 198U);
  EXPECT_TRUE(cut.truncated);
  // 196 ASCII bytes then the character fits exactly in 199.
  const auto fits = makeLogLine(LogLevel::INFO, std::string(196, 'a') + "\xE2\x82\xAC");
  EXPECT_EQ(fits.length, 199U);
  EXPECT_FALSE(fits.truncated);
}

TEST(LogLine, LevelLetters)
{
  EXPECT_EQ(core::levelLetter(LogLevel::ERROR), 'E');
  EXPECT_EQ(core::levelLetter(LogLevel::WARN), 'W');
  EXPECT_EQ(core::levelLetter(LogLevel::INFO), 'I');
  EXPECT_EQ(core::levelLetter(LogLevel::DEBUG), 'D');
  EXPECT_EQ(core::levelLetter(LogLevel::VERBOSE), 'V');
}

TEST(LogForwarder, KeepsOrderAcrossSourceAndPushedEvents)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 16);
  RecordingSink sink;
  forwarder.step(LinkState::CONNECTED, sink);
  source.add(line("s1"));
  source.add(line("s2"));
  forwarder.push(line("e1"));
  source.add(line("s3"));
  forwarder.push(line("e2"));
  for (int i = 0; i < 6; ++i)
  {
    source.add(line("t" + std::to_string(i)));
  }
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_EQ(sink.texts, (std::vector<std::string>{"s1", "s2", "e1", "s3", "e2", "t0", "t1", "t2",
                                                  "t3", "t4", "t5"}));
}

TEST(LogForwarder, CountsSourceLostLinesWhileLinkIsUp)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 16);
  RecordingSink sink;
  source.setLost(5); // before any client: not counted
  forwarder.step(LinkState::DISCONNECTED, sink);
  EXPECT_EQ(forwarder.dropped(), 0U);
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_EQ(forwarder.dropped(), 0U);
  source.setLost(8);
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_EQ(forwarder.dropped(), 3U);
  source.setLost(9);
  forwarder.step(LinkState::SILENT, sink);
  EXPECT_EQ(forwarder.dropped(), 4U);
  source.setLost(20); // lost while disconnected: not counted
  forwarder.step(LinkState::DISCONNECTED, sink);
  forwarder.step(LinkState::CONNECTED, sink);
  EXPECT_EQ(forwarder.dropped(), 4U);
  for (int i = 0; i < 65; ++i)
  {
    forwarder.push(line("x"));
  }
  EXPECT_EQ(forwarder.dropped(), 5U);
}

TEST(LogForwarder, QueueOverflowWhileDisconnectedIsNotCounted)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 16);
  RecordingSink sink;
  forwarder.step(LinkState::DISCONNECTED, sink);
  for (int i = 0; i < 100; ++i)
  {
    forwarder.push(line("x"));
  }
  EXPECT_EQ(forwarder.dropped(), 0U);
  forwarder.step(LinkState::DISCONNECTED, sink);
  EXPECT_EQ(forwarder.dropped(), 0U);
}

TEST(LogForwarder, CountsEventRingDropsWhileLinkIsUp)
{
  test::FakeLogSource source;
  LogForwarder forwarder(source, LogLevel::VERBOSE, 16);
  forwarder.observeEventDrops(LinkState::DISCONNECTED, 4); // before any client: not counted
  EXPECT_EQ(forwarder.dropped(), 0U);
  forwarder.observeEventDrops(LinkState::CONNECTED, 6);
  EXPECT_EQ(forwarder.dropped(), 2U);
  forwarder.observeEventDrops(LinkState::SILENT, 7);
  EXPECT_EQ(forwarder.dropped(), 3U);
  forwarder.observeEventDrops(LinkState::DISCONNECTED, 50);
  forwarder.observeEventDrops(LinkState::CONNECTED, 50);
  EXPECT_EQ(forwarder.dropped(), 3U);
}

} // namespace
