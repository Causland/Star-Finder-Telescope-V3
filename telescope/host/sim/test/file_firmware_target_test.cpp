/// @file
/// Tests for sim::FileFirmwareTarget.

#include "sim/file_firmware_target.hpp"
#include "sim/sha256.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <ios>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

namespace
{

/// A target over a fresh directory under the test's temporary directory.
class FileFirmwareTargetTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    m_dir = std::filesystem::path{::testing::TempDir()} /
            (std::string{"fw_"} + ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::remove_all(m_dir);
  }

  void TearDown() override { std::filesystem::remove_all(m_dir); }

  std::filesystem::path m_dir; ///< The target's directory.
};

TEST_F(FileFirmwareTargetTest, ReportsSlotSize)
{
  sim::FileFirmwareTarget target{m_dir, 1234};

  EXPECT_EQ(target.slotSizeBytes(), 1234U);
  EXPECT_EQ(sim::SIM_SLOT_SIZE_BYTES, 0x1A9000U);
}

TEST_F(FileFirmwareTargetTest, WritesHashesAndMarksPending)
{
  sim::FileFirmwareTarget target{m_dir / "nested", 1024};
  const std::array image{std::byte{'a'}, std::byte{'b'}, std::byte{'c'}};

  ASSERT_TRUE(target.begin());
  ASSERT_TRUE(target.write(std::span{image}.first(2)));
  ASSERT_TRUE(target.write(std::span{image}.subspan(2)));
  const std::optional<core::Sha256Digest> digest{target.finish()};

  sim::Sha256 expected;
  expected.update(image);
  ASSERT_TRUE(digest.has_value());
  EXPECT_EQ(*digest, expected.digest());
  std::ifstream file{m_dir / "nested" / "slot.bin", std::ios::binary};
  const std::vector<char> stored{std::istreambuf_iterator<char>{file},
                                 std::istreambuf_iterator<char>{}};
  EXPECT_EQ(stored, (std::vector<char>{'a', 'b', 'c'}));

  ASSERT_TRUE(target.activate());
  EXPECT_TRUE(std::filesystem::exists(m_dir / "nested" / "pending"));
}

TEST_F(FileFirmwareTargetTest, BeginTruncatesAnEarlierImage)
{
  sim::FileFirmwareTarget target{m_dir, 1024};
  const std::array image{std::byte{1}, std::byte{2}, std::byte{3}};
  ASSERT_TRUE(target.begin());
  ASSERT_TRUE(target.write(image));
  ASSERT_TRUE(target.begin());

  EXPECT_EQ(std::filesystem::file_size(m_dir / "slot.bin"), 0U);
}

TEST_F(FileFirmwareTargetTest, PendingSurvivesNewInstance)
{
  {
    sim::FileFirmwareTarget target{m_dir, 1024};
    EXPECT_FALSE(target.pendingVerify());
    ASSERT_TRUE(target.begin());
    ASSERT_TRUE(target.finish().has_value());
    ASSERT_TRUE(target.activate());
    EXPECT_FALSE(target.pendingVerify());
  }

  sim::FileFirmwareTarget second{m_dir, 1024};
  EXPECT_TRUE(second.pendingVerify());
  EXPECT_TRUE(second.markValid());

  sim::FileFirmwareTarget third{m_dir, 1024};
  EXPECT_FALSE(third.pendingVerify());
}

TEST_F(FileFirmwareTargetTest, AbortRemovesSlot)
{
  sim::FileFirmwareTarget target{m_dir, 1024};
  const std::array image{std::byte{1}};
  ASSERT_TRUE(target.begin());
  ASSERT_TRUE(target.write(image));
  ASSERT_TRUE(std::filesystem::exists(m_dir / "slot.bin"));

  target.abort();

  EXPECT_FALSE(std::filesystem::exists(m_dir / "slot.bin"));
}

TEST_F(FileFirmwareTargetTest, RefusesAWriteBeyondTheSlot)
{
  sim::FileFirmwareTarget target{m_dir, 2};
  const std::array image{std::byte{1}, std::byte{2}, std::byte{3}};
  ASSERT_TRUE(target.begin());

  EXPECT_FALSE(target.write(image));
}

} // namespace
