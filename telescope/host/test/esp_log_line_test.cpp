/// @file
/// Tests for parsing captured ESP-IDF log lines and the capture ring.

#include "core/log/log_capture.hpp"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace
{

std::string textOf(const core::LogLine_t& line)
{
  return {line.text.data(), line.length};
}

TEST(EspLogLine, LevelLetterSetsTheLevel)
{
  EXPECT_EQ(core::parseLogLine("E (123) tag: x").level, core::LogLevel::ERROR);
  EXPECT_EQ(core::parseLogLine("W (123) tag: x").level, core::LogLevel::WARN);
  EXPECT_EQ(core::parseLogLine("I (123) tag: x").level, core::LogLevel::INFO);
  EXPECT_EQ(core::parseLogLine("D (123) tag: x").level, core::LogLevel::DEBUG);
  EXPECT_EQ(core::parseLogLine("V (123) tag: x").level, core::LogLevel::VERBOSE);
  EXPECT_EQ(textOf(core::parseLogLine("E (123) tag: x\n")), "E (123) tag: x");
}

TEST(EspLogLine, NoPrefixIsInfo)
{
  EXPECT_EQ(core::parseLogLine("hello").level, core::LogLevel::INFO);
  EXPECT_EQ(core::parseLogLine("Error: x").level, core::LogLevel::INFO);
  EXPECT_EQ(core::parseLogLine("E: x").level, core::LogLevel::INFO);
  EXPECT_EQ(core::parseLogLine("").length, 0U);
}

TEST(EspLogLine, AnsiColourCodesAreStripped)
{
  const core::LogLine_t line{core::parseLogLine("\x1b[0;31mE (5) t: bad\x1b[0m\n")};
  EXPECT_EQ(line.level, core::LogLevel::ERROR);
  EXPECT_EQ(textOf(line), "E (5) t: bad");
}

TEST(EspLogLine, AnUnfinishedColourCodeIsDropped)
{
  EXPECT_EQ(textOf(core::parseLogLine("abc\x1b[0;3")), "abc");
}

TEST(EspLogLine, ACallerTruncationIsKept)
{
  EXPECT_TRUE(core::parseLogLine("I (1) t: x", true).truncated);
  EXPECT_FALSE(core::parseLogLine("I (1) t: x").truncated);
  EXPECT_TRUE(core::parseLogLine(std::string(300, 'a')).truncated);
}

TEST(EspLogLine, ACutInsideAMultiByteCharacterDropsTheFragment)
{
  const std::string euro{"\xE2\x82\xAC"}; // 3 bytes
  for (std::size_t keep{1}; keep < euro.size(); ++keep)
  {
    const core::LogLine_t line{core::parseLogLine("I (1) t: ab" + euro.substr(0, keep), true)};
    EXPECT_EQ(textOf(line), "I (1) t: ab") << keep;
    EXPECT_TRUE(line.truncated);
  }
  EXPECT_EQ(textOf(core::parseLogLine("I (1) t: " + euro, true)), "I (1) t: " + euro);
  // A whole character is kept when nothing was cut.
  EXPECT_EQ(textOf(core::parseLogLine("x\xE2\x82")), "x\xE2\x82");
}

TEST(EspLogLine, ACutAtTheRawLimitEndsOnWholeCharacters)
{
  core::LogCapture capture;
  std::string raw(core::RAW_LOG_MAX - 4, 'a');
  raw += "\xE2\x82\xAC\xE2\x82\xAC"; // the second one is cut at the limit
  capture.push(raw);
  std::array<core::LogLine_t, 1> out{};
  ASSERT_EQ(capture.drain(out), 1U);
  EXPECT_TRUE(out.at(0).truncated);
  const std::string text{textOf(out.at(0))};
  EXPECT_EQ(text.substr(text.size() - 3), "\xE2\x82\xAC");
}

TEST(EspLogLine, ACutAfterAnEscapeLeavesNoEscapeBytes)
{
  EXPECT_EQ(textOf(core::parseLogLine("abc\x1b", true)), "abc");
  EXPECT_EQ(textOf(core::parseLogLine("abc\x1b[", true)), "abc");
  EXPECT_EQ(textOf(core::parseLogLine("abc\x1b[0;3", true)), "abc");
}

TEST(LogCapture, DrainsInOrder)
{
  core::LogCapture capture;
  capture.push("I (1) a: one\n");
  capture.push("W (2) a: two\n");
  std::array<core::LogLine_t, 4> out{};
  ASSERT_EQ(capture.drain(out), 2U);
  EXPECT_EQ(textOf(out.at(0)), "I (1) a: one");
  EXPECT_EQ(out.at(1).level, core::LogLevel::WARN);
  EXPECT_EQ(capture.drain(out), 0U);
  EXPECT_EQ(capture.lost(), 0U);
}

TEST(LogCapture, ParsesOnDrainNotOnPush)
{
  core::LogCapture capture;
  capture.push("\x1b[0;31mE (5) t: bad\x1b[0m\n");
  std::array<core::LogLine_t, 1> out{};
  ASSERT_EQ(capture.drain(out), 1U);
  EXPECT_EQ(out.at(0).level, core::LogLevel::ERROR);
  EXPECT_EQ(textOf(out.at(0)), "E (5) t: bad");
}

TEST(LogCapture, ALongRawLineIsCutAndFlagged)
{
  core::LogCapture capture;
  capture.push(std::string(core::RAW_LOG_MAX + 50, 'a'));
  capture.push("I (1) t: x", true);
  std::array<core::LogLine_t, 2> out{};
  ASSERT_EQ(capture.drain(out), 2U);
  EXPECT_TRUE(out.at(0).truncated);
  EXPECT_LE(out.at(0).length, core::LOG_TEXT_MAX);
  EXPECT_TRUE(out.at(1).truncated);
}

TEST(LogCapture, OverflowDropsTheNewLineAndCountsIt)
{
  core::LogCapture capture;
  for (std::size_t i{}; i < core::LOG_CAPTURE_SLOTS + 5; ++i)
  {
    capture.push("I (1) a: " + std::to_string(i));
  }
  EXPECT_EQ(capture.lost(), 5U);
  std::array<core::LogLine_t, core::LOG_CAPTURE_SLOTS + 5> out{};
  ASSERT_EQ(capture.drain(out), core::LOG_CAPTURE_SLOTS);
  EXPECT_EQ(textOf(out.at(0)), "I (1) a: 0");
  EXPECT_EQ(textOf(out.at(core::LOG_CAPTURE_SLOTS - 1)),
            "I (1) a: " + std::to_string(core::LOG_CAPTURE_SLOTS - 1));
}

TEST(LogCapture, SpaceIsReusedAfterADrain)
{
  core::LogCapture capture;
  std::array<core::LogLine_t, 8> out{};
  for (int round{}; round < 5; ++round)
  {
    for (std::size_t i{}; i < core::LOG_CAPTURE_SLOTS; ++i)
    {
      capture.push("x");
    }
    std::size_t total{};
    while (const std::size_t n{capture.drain(out)})
    {
      total += n;
    }
    EXPECT_EQ(total, core::LOG_CAPTURE_SLOTS);
  }
  EXPECT_EQ(capture.lost(), 0U);
}

TEST(LogCapture, ManyProducersLoseNothingThatItReportsKept)
{
  core::LogCapture capture;
  constexpr int PRODUCERS{4};
  constexpr int PER_PRODUCER{2000};
  std::atomic<bool> done{false};
  std::size_t drained{};
  std::thread consumer{[&]
                       {
                         std::array<core::LogLine_t, 8> out{};
                         while (!done.load())
                         {
                           drained += capture.drain(out);
                         }
                         while (const std::size_t n{capture.drain(out)})
                         {
                           drained += n;
                         }
                       }};
  std::vector<std::thread> producers;
  for (int p{}; p < PRODUCERS; ++p)
  {
    producers.emplace_back(
        [&]
        {
          for (int i{}; i < PER_PRODUCER; ++i)
          {
            capture.push("I (1) p: line");
          }
        });
  }
  for (std::thread& t : producers)
  {
    t.join();
  }
  done.store(true);
  consumer.join();
  EXPECT_EQ(drained + capture.lost(), static_cast<std::size_t>(PRODUCERS * PER_PRODUCER));
}

} // namespace
