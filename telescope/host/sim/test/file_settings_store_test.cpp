/// @file
/// Tests for sim::FileSettingsStore.

#include "sim/file_settings_store.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <expected>
#include <filesystem>
#include <optional>

namespace
{

/// A store in a fresh file under the test's temporary directory.
class FileSettingsStoreTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    m_path =
        std::filesystem::path{::testing::TempDir()} /
        (std::string{::testing::UnitTest::GetInstance()->current_test_info()->name()} + ".bin");
    std::filesystem::remove(m_path);
  }

  void TearDown() override { std::filesystem::remove(m_path); }

  std::filesystem::path m_path; ///< The store's file.
};

TEST_F(FileSettingsStoreTest, LoadsNothingWithoutAFile)
{
  sim::FileSettingsStore store{m_path};
  std::array<std::byte, 8> buffer{};

  EXPECT_EQ(store.load(buffer), std::nullopt);
}

TEST_F(FileSettingsStoreTest, LoadsWhatWasSaved)
{
  const std::array blob{std::byte{1}, std::byte{2}, std::byte{3}};
  ASSERT_TRUE(sim::FileSettingsStore{m_path}.save(blob));

  sim::FileSettingsStore store{m_path};
  std::array<std::byte, 8> buffer{};
  const std::optional<std::size_t> count{store.load(buffer)};

  ASSERT_EQ(count, std::optional<std::size_t>{blob.size()});
  EXPECT_EQ(buffer.at(0), std::byte{1});
  EXPECT_EQ(buffer.at(2), std::byte{3});
}

TEST_F(FileSettingsStoreTest, ASaveReplacesTheOldBlob)
{
  sim::FileSettingsStore store{m_path};
  ASSERT_TRUE(store.save(std::array{std::byte{1}, std::byte{2}, std::byte{3}}));
  ASSERT_TRUE(store.save(std::array{std::byte{9}}));

  std::array<std::byte, 8> buffer{};
  ASSERT_EQ(store.load(buffer), std::optional<std::size_t>{1});
  EXPECT_EQ(buffer.at(0), std::byte{9});
}

TEST_F(FileSettingsStoreTest, LoadsNothingWhenTheBlobDoesNotFit)
{
  sim::FileSettingsStore store{m_path};
  ASSERT_TRUE(store.save(std::array{std::byte{1}, std::byte{2}, std::byte{3}}));

  std::array<std::byte, 2> buffer{};
  EXPECT_EQ(store.load(buffer), std::nullopt);
}

} // namespace
