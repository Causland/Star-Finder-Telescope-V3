/// @file
/// Tests for sim::LogRing.

#include "sim/log_ring.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <string>
#include <string_view>

namespace
{

/// @param[in] line a line.
/// @return its text.
std::string textOf(const core::LogLine_t& line)
{
  return std::string{line.text.data(), line.length};
}

TEST(LogRing, DrainsInWriteOrder)
{
  sim::LogRing ring;
  ring.write(core::LogLevel::INFO, "one");
  ring.write(core::LogLevel::WARN, "two\n");

  std::array<core::LogLine_t, 4> out{};
  ASSERT_EQ(ring.drain(out), 2U);
  EXPECT_EQ(textOf(out.at(0)), "one");
  EXPECT_EQ(textOf(out.at(1)), "two");
  EXPECT_EQ(out.at(1).level, core::LogLevel::WARN);
  EXPECT_EQ(ring.drain(out), 0U);
}

TEST(LogRing, DropsNewLinesWhenFullAndCountsThem)
{
  sim::LogRing ring;
  for (std::size_t i{}; i < sim::LOG_RING_LINES + 3; ++i)
  {
    ring.write(core::LogLevel::INFO, std::to_string(i));
  }

  EXPECT_EQ(ring.lost(), 3U);
  std::array<core::LogLine_t, 2> out{};
  ASSERT_EQ(ring.drain(out), 2U);
  EXPECT_EQ(textOf(out.at(0)), "0");
  EXPECT_EQ(textOf(out.at(1)), "1");
}

TEST(LogRing, KeepsOrderAcrossTheWrap)
{
  sim::LogRing ring;
  std::array<core::LogLine_t, sim::LOG_RING_LINES> out{};
  for (std::size_t i{}; i < sim::LOG_RING_LINES - 1; ++i)
  {
    ring.write(core::LogLevel::INFO, "x");
  }
  ASSERT_EQ(ring.drain(out), sim::LOG_RING_LINES - 1);

  ring.write(core::LogLevel::INFO, "a");
  ring.write(core::LogLevel::INFO, "b");
  ring.write(core::LogLevel::INFO, "c");

  ASSERT_EQ(ring.drain(out), 3U);
  EXPECT_EQ(textOf(out.at(0)), "a");
  EXPECT_EQ(textOf(out.at(2)), "c");
  EXPECT_EQ(ring.lost(), 0U);
}

} // namespace
