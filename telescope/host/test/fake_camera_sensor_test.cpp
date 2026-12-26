/// @file
/// FakeCameraSensor reports the frames and failures the test set, as the camera tests rely on.

#include "core/hw/camera_sensor.hpp"
#include "fakes/fake_camera_sensor.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <optional>

TEST(FakeCameraSensor, ReportsFrameSizePerResolution)
{
  test::FakeCameraSensor fake{};
  fake.vgaBytes = 10;
  fake.uxgaBytes = 20;
  core::CameraSensor& sensor{fake};

  ASSERT_TRUE(sensor.startCapture(core::Resolution::UXGA_1600x1200));
  EXPECT_EQ(sensor.frameSize(), std::optional<std::size_t>{20});
  ASSERT_TRUE(sensor.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(sensor.frameSize(), std::optional<std::size_t>{10});
}

TEST(FakeCameraSensor, NeverFinishLeavesTheSizeUnknown)
{
  test::FakeCameraSensor fake{};
  fake.neverFinish = true;
  core::CameraSensor& sensor{fake};

  ASSERT_TRUE(sensor.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(sensor.frameSize(), std::nullopt);
}

TEST(FakeCameraSensor, ReadsTheFrameInPiecesThenZero)
{
  test::FakeCameraSensor fake{};
  fake.vgaBytes = 5;
  core::CameraSensor& sensor{fake};
  std::array<std::byte, 4> out{};

  ASSERT_TRUE(sensor.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(sensor.read(out), 4U);
  EXPECT_EQ(sensor.read(out), 1U);
  EXPECT_EQ(sensor.read(out), 0U);
}

TEST(FakeCameraSensor, FailAfterBytesStopsTheRead)
{
  test::FakeCameraSensor fake{};
  fake.vgaBytes = 10;
  fake.failAfterBytes = 6;
  core::CameraSensor& sensor{fake};
  std::array<std::byte, 4> out{};

  ASSERT_TRUE(sensor.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(sensor.read(out), 4U);
  EXPECT_EQ(sensor.read(out), 2U);
  EXPECT_EQ(sensor.read(out), 0U);
}

TEST(FakeCameraSensor, RecordsConfigureAndFailsOnRequest)
{
  test::FakeCameraSensor fake{};
  core::CameraSensor& sensor{fake};

  EXPECT_TRUE(sensor.configure({.autoExposure = false, .exposureUs = 500, .gain = 2.0F}));
  EXPECT_FALSE(fake.lastSettings.autoExposure);
  EXPECT_EQ(fake.lastSettings.exposureUs, 500U);

  // cppcheck-suppress unreadVariable ; false positive: `configure` reads it through `sensor`.
  fake.failConfigure = true;
  EXPECT_FALSE(sensor.configure({}));
  EXPECT_EQ(sensor.limits().exposureMaxUs, 66000U);
}
