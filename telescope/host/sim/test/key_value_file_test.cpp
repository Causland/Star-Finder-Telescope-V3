/// @file
/// Tests for the scenario file's syntax.

#include "sim/key_value_file.hpp"

#include <gtest/gtest.h>

#include <optional>

namespace
{

TEST(KeyValueFile, PrefixesKeysWithTheirSection)
{
  const auto entries{sim::parseKeyValues("top = 1\n[site]\nlat_deg = 40.5\n")};

  if (!entries)
  {
    FAIL() << "no entries";
  }
  ASSERT_EQ(entries->size(), 2U);
  EXPECT_EQ(entries->at(0).key, "top");
  EXPECT_EQ(entries->at(1).key, "site.lat_deg");
  EXPECT_EQ(entries->at(1).value, "40.5");
  EXPECT_EQ(entries->at(1).line, 3U);
}

TEST(KeyValueFile, SkipsCommentsAndBlankLines)
{
  const auto entries{sim::parseKeyValues("# heading\n\n  key = a b  # note\n")};

  if (!entries)
  {
    FAIL() << "no entries";
  }
  ASSERT_EQ(entries->size(), 1U);
  EXPECT_EQ(entries->at(0).value, "a b");
}

TEST(KeyValueFile, ReadsALastLineWithoutANewline)
{
  const auto entries{sim::parseKeyValues("a = 1\nb = 2")};

  if (!entries)
  {
    FAIL() << "no entries";
  }
  EXPECT_EQ(entries->size(), 2U);
}

TEST(KeyValueFile, KeepsRepeatedKeysInOrder)
{
  const auto entries{sim::parseKeyValues("[events]\nat = 1 x\nat = 2 y\n")};

  if (!entries)
  {
    FAIL() << "no entries";
  }
  ASSERT_EQ(entries->size(), 2U);
  EXPECT_EQ(entries->at(1).value, "2 y");
}

TEST(KeyValueFile, RejectsALineWithoutEquals)
{
  const auto entries{sim::parseKeyValues("a = 1\njunk\n")};

  ASSERT_FALSE(entries);
  EXPECT_EQ(entries.error().line, 2U);
}

TEST(KeyValueFile, RejectsAnUnclosedSection)
{
  EXPECT_FALSE(sim::parseKeyValues("[site\n"));
}

TEST(KeyValueFile, ParsesNumbersAndBooleans)
{
  EXPECT_EQ(sim::parseDouble("-12.5"), std::optional<double>{-12.5});
  EXPECT_EQ(sim::parseDouble("12x"), std::nullopt);
  EXPECT_EQ(sim::parseDouble(""), std::nullopt);
  EXPECT_EQ(sim::parseBool("true"), std::optional<bool>{true});
  EXPECT_EQ(sim::parseBool("yes"), std::nullopt);
}

} // namespace
