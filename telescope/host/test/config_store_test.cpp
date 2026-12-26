/// @file
/// ConfigStore loads the stored config or falls back to defaults, stages and commits changes,
/// and saves through SettingsStore.

#include "config_sample.hpp"
#include "core/axis_id.hpp"
#include "core/config/config.hpp"
#include "core/config/config_store.hpp"
#include "fakes/fake_settings_store.hpp"
#include "proto/config.pb.h"

#include <gtest/gtest.h>
#include <pb_encode.h>

#include <array>
#include <cstddef>
#include <span>
#include <string_view>
#include <vector>

namespace
{

/// A change setting one axis's `pid.kp`.
///
/// @param[in] axis the axis.
/// @param[in] kp the gain.
starfinder_Config kpChange(core::AxisId axis, double kp)
{
  starfinder_Config changes starfinder_Config_init_zero;
  starfinder_AxisConfig& wireAxis{axis == core::AxisId::AZ ? changes.az : changes.el};
  (axis == core::AxisId::AZ ? changes.has_az : changes.has_el) = true;
  wireAxis.has_pid = true;
  wireAxis.pid.has_kp = true;
  wireAxis.pid.kp = kp;
  return changes;
}

/// A config message as the store writes it.
///
/// @param[in] config the message.
std::vector<std::byte> blob(const starfinder_Config& config)
{
  std::array<pb_byte_t, starfinder_Config_size> buffer{};
  pb_ostream_t stream{pb_ostream_from_buffer(buffer.data(), buffer.size())};
  EXPECT_TRUE(pb_encode(&stream, starfinder_Config_fields, &config));
  const std::span<const std::byte> written{
      std::as_bytes(std::span{buffer}.first(stream.bytes_written))};
  return {written.begin(), written.end()};
}

class ConfigStoreTest : public ::testing::Test
{
protected:
  /// `pid.kp` of an axis in the current config.
  ///
  /// @param[in] store the store.
  /// @param[in] axis the axis's index.
  [[nodiscard]] static double kp(const core::ConfigStore& store, std::size_t axis)
  {
    return store.current().control.axes.at(axis).pid.kP;
  }

  test::FakeSettingsStore m_settings; ///< Storage.
};

TEST_F(ConfigStoreTest, NothingStoredBootsOnDefaults)
{
  const core::ConfigStore store{test::validConfig(), m_settings};
  EXPECT_EQ(store.snapshot().source, core::ConfigSource::NOTHING_STORED);
  EXPECT_FALSE(store.snapshot().unsaved);
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.01);
}

TEST_F(ConfigStoreTest, GarbageBootsOnDefaults)
{
  const std::vector<std::byte> garbage(8, std::byte{0xFF});
  m_settings.setStored(garbage);
  const core::ConfigStore store{test::validConfig(), m_settings};
  EXPECT_EQ(store.snapshot().source, core::ConfigSource::UNREADABLE);
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.01);
}

TEST_F(ConfigStoreTest, StoredValueOutOfBoundsBootsOnDefaults)
{
  m_settings.setStored(blob(kpChange(core::AxisId::AZ, 5.0)));
  const core::ConfigStore store{test::validConfig(), m_settings};
  EXPECT_EQ(store.snapshot().source, core::ConfigSource::INVALID);
  EXPECT_EQ(std::string_view{store.invalidField().value_or(core::FieldPath{}).data()}, "az.pid.kp");
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.01);
}

TEST_F(ConfigStoreTest, StoredConfigLoads)
{
  core::Config_t stored{test::validConfig()};
  stored.control.axes.at(core::EL).pid.kP = 0.02;
  m_settings.setStored(blob(core::toWire(stored)));
  const core::ConfigStore store{test::validConfig(), m_settings};
  EXPECT_EQ(store.snapshot().source, core::ConfigSource::STORED);
  EXPECT_FALSE(store.invalidField().has_value());
  EXPECT_DOUBLE_EQ(kp(store, core::EL), 0.02);
}

TEST_F(ConfigStoreTest, MissingStoredFieldsTakeDefaults)
{
  m_settings.setStored(blob(kpChange(core::AxisId::AZ, 0.02)));
  const core::ConfigStore store{test::validConfig(), m_settings};
  EXPECT_EQ(store.snapshot().source, core::ConfigSource::STORED);
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.02);
  EXPECT_DOUBLE_EQ(kp(store, core::EL), 0.01);
}

TEST_F(ConfigStoreTest, BlobWithoutGpsLoadsWithTheDefault)
{
  // What a board saved before the GPS section existed.
  // cppcheck-suppress ignoredReturnValue ; false positive: it initializes `old`.
  starfinder_Config old{core::toWire(test::otherConfig())};
  old.has_gps = false;
  m_settings.setStored(blob(old));
  const core::ConfigStore store{test::validConfig(), m_settings};
  EXPECT_EQ(store.snapshot().source, core::ConfigSource::STORED);
  EXPECT_EQ(store.current().gps.staleTimeoutUs, test::validConfig().gps.staleTimeoutUs);
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.02);
}

TEST_F(ConfigStoreTest, StageDoesNotChangeCurrent)
{
  core::ConfigStore store{test::validConfig(), m_settings};
  EXPECT_TRUE(store.stage(kpChange(core::AxisId::AZ, 0.02)).has_value());
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.01);
}

TEST_F(ConfigStoreTest, StageRejectsAndNamesTheField)
{
  core::ConfigStore store{test::validConfig(), m_settings};
  const auto staged{store.stage(kpChange(core::AxisId::AZ, 2.0))};
  ASSERT_FALSE(staged.has_value());
  EXPECT_EQ(std::string_view{staged.error().data()}, "az.pid.kp");
}

TEST_F(ConfigStoreTest, CommitMakesStagedCurrentAndUnsaved)
{
  core::ConfigStore store{test::validConfig(), m_settings};
  ASSERT_TRUE(store.stage(kpChange(core::AxisId::AZ, 0.02)).has_value());
  EXPECT_FALSE(store.commit());
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.02);
  EXPECT_TRUE(store.snapshot().unsaved);
}

TEST_F(ConfigStoreTest, CommitReportsRebootValues)
{
  core::ConfigStore store{test::validConfig(), m_settings};
  starfinder_Config reversed starfinder_Config_init_zero;
  reversed.has_az = true;
  reversed.az.has_reversed = true;
  reversed.az.reversed = true;
  ASSERT_TRUE(store.stage(reversed).has_value());
  EXPECT_TRUE(store.commit());

  // Still differs from the config loaded at boot.
  ASSERT_TRUE(store.stage(kpChange(core::AxisId::AZ, 0.02)).has_value());
  EXPECT_TRUE(store.commit());
}

TEST_F(ConfigStoreTest, DiscardKeepsCurrent)
{
  core::ConfigStore store{test::validConfig(), m_settings};
  ASSERT_TRUE(store.stage(kpChange(core::AxisId::AZ, 0.02)).has_value());
  store.discard();
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.01);
  EXPECT_FALSE(store.snapshot().unsaved);
}

TEST_F(ConfigStoreTest, StageDefaultsResets)
{
  core::ConfigStore store{test::validConfig(), m_settings};
  ASSERT_TRUE(store.stage(kpChange(core::AxisId::AZ, 0.02)).has_value());
  (void)store.commit();
  EXPECT_DOUBLE_EQ(store.stageDefaults().control.axes.at(core::AZ).pid.kP, 0.01);
  (void)store.commit();
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.01);
  EXPECT_TRUE(store.snapshot().unsaved);
}

TEST_F(ConfigStoreTest, SaveWritesWhatLoads)
{
  core::ConfigStore store{test::validConfig(), m_settings};
  ASSERT_TRUE(store.stage(kpChange(core::AxisId::AZ, 0.02)).has_value());
  (void)store.commit();
  EXPECT_TRUE(store.save().has_value());
  EXPECT_FALSE(store.snapshot().unsaved);
  EXPECT_EQ(m_settings.saveCount(), 1);

  const core::ConfigStore rebooted{test::validConfig(), m_settings};
  EXPECT_EQ(rebooted.snapshot().source, core::ConfigSource::STORED);
  EXPECT_DOUBLE_EQ(kp(rebooted, core::AZ), 0.02);
}

TEST_F(ConfigStoreTest, FailedSaveKeepsUnsaved)
{
  core::ConfigStore store{test::validConfig(), m_settings};
  ASSERT_TRUE(store.stage(kpChange(core::AxisId::AZ, 0.02)).has_value());
  (void)store.commit();
  m_settings.failSaves(true);
  const auto saved{store.save()};
  ASSERT_FALSE(saved.has_value());
  EXPECT_EQ(saved.error(), test::FakeSettingsStore::SAVE_ERROR);
  EXPECT_TRUE(store.snapshot().unsaved);
  EXPECT_DOUBLE_EQ(kp(store, core::AZ), 0.02);
}

TEST(ConfigSource, NamesForTheBootLog)
{
  EXPECT_EQ(std::string_view{core::sourceName(core::ConfigSource::STORED)}, "STORED");
  EXPECT_EQ(std::string_view{core::sourceName(core::ConfigSource::NOTHING_STORED)},
            "NOTHING_STORED");
  EXPECT_EQ(std::string_view{core::sourceName(core::ConfigSource::UNREADABLE)}, "UNREADABLE");
  EXPECT_EQ(std::string_view{core::sourceName(core::ConfigSource::INVALID)}, "INVALID");
}

} // namespace
