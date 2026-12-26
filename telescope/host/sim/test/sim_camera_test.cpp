/// @file
/// Tests for sim::SimCamera.

#include "core/hw/camera_sensor.hpp"
#include "sim/sim_camera.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace
{

/// Capture one frame and read all of it.
///
/// @param[in,out] cam the camera.
/// @param[in] res the frame's resolution.
std::vector<std::byte> captureFrame(sim::SimCamera& cam, core::Resolution res)
{
  EXPECT_TRUE(cam.startCapture(res));
  const auto size = cam.frameSize();
  EXPECT_TRUE(size.has_value());
  std::vector<std::byte> out(size.value_or(0));
  EXPECT_EQ(cam.read(out), out.size());
  return out;
}

/// @param[in] b the bytes.
/// @param[in] i the index of the high byte.
///
/// @return the big-endian 16-bit value at `i`.
unsigned be16(const std::vector<std::byte>& b, std::size_t i)
{
  return (static_cast<unsigned>(b[i]) << 8U) | static_cast<unsigned>(b[i + 1]);
}

/// Find the SOF0 marker and return {width, height}.
///
/// @param[in] b the JPEG's bytes.
std::optional<std::array<unsigned, 2>> sofDimensions(const std::vector<std::byte>& b)
{
  for (std::size_t i = 2; i + 9 < b.size();)
  {
    if (b[i] != std::byte{0xFF})
    {
      return std::nullopt;
    }
    const auto marker = static_cast<unsigned>(b[i + 1]);
    if (marker == 0xC0)
    {
      return std::array<unsigned, 2>{be16(b, i + 7), be16(b, i + 5)};
    }
    i += 2 + be16(b, i + 2);
  }
  return std::nullopt;
}

TEST(SimCamera, FrameIsJpegAtRequestedResolution)
{
  sim::SimCamera cam;
  for (const auto& [res, w, h] : {std::tuple{core::Resolution::VGA_640x480, 640U, 480U},
                                  std::tuple{core::Resolution::UXGA_1600x1200, 1600U, 1200U}})
  {
    const auto jpeg = captureFrame(cam, res);
    ASSERT_GT(jpeg.size(), 4U);
    EXPECT_EQ(jpeg[0], std::byte{0xFF});
    EXPECT_EQ(jpeg[1], std::byte{0xD8});
    EXPECT_EQ(jpeg[jpeg.size() - 2], std::byte{0xFF});
    EXPECT_EQ(jpeg[jpeg.size() - 1], std::byte{0xD9});
    const auto dims = sofDimensions(jpeg);
    ASSERT_TRUE(dims.has_value());
    EXPECT_EQ((*dims)[0], w);
    EXPECT_EQ((*dims)[1], h);
    EXPECT_LT(jpeg.size(), cam.fifoLimitBytes());
  }
}

TEST(SimCamera, FrameSizeIsNotDoneBeforeAnyCapture)
{
  sim::SimCamera cam;
  EXPECT_FALSE(cam.frameSize().has_value());
}

TEST(SimCamera, DiskBrightnessFollowsExposureAndGain)
{
  sim::SimCamera cam;
  ASSERT_TRUE(cam.configure({.autoExposure = false, .exposureUs = 4000, .gain = 1.0F}));
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  const auto base = cam.lastCentreLevel();
  EXPECT_EQ(base, 32);

  ASSERT_TRUE(cam.configure({.autoExposure = false, .exposureUs = 8000, .gain = 1.0F}));
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(cam.lastCentreLevel(), 64);

  ASSERT_TRUE(cam.configure({.autoExposure = false, .exposureUs = 4000, .gain = 2.0F}));
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(cam.lastCentreLevel(), 64);

  ASSERT_TRUE(cam.configure({.autoExposure = false, .exposureUs = 33000, .gain = 32.0F}));
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(cam.lastCentreLevel(), 255);

  ASSERT_TRUE(cam.configure({.autoExposure = true}));
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(cam.lastCentreLevel(), sim::SimCamera::AUTO_LEVEL);
}

TEST(SimCamera, ConfigureClampsToLimits)
{
  sim::SimCamera cam;
  const auto lim = cam.limits();
  EXPECT_EQ(lim.exposureMinUs, 50U);
  EXPECT_EQ(lim.exposureMaxUs, 33000U);
  EXPECT_EQ(lim.gainMax, 32.0F);

  ASSERT_TRUE(cam.configure({.autoExposure = false, .exposureUs = 1, .gain = 0.1F}));
  EXPECT_EQ(cam.settings().exposureUs, 50U);
  EXPECT_EQ(cam.settings().gain, 1.0F);

  ASSERT_TRUE(cam.configure({.autoExposure = false, .exposureUs = 1'000'000, .gain = 99.0F}));
  EXPECT_EQ(cam.settings().exposureUs, 33000U);
  EXPECT_EQ(cam.settings().gain, 32.0F);
  EXPECT_FALSE(cam.settings().autoExposure);
}

TEST(SimCamera, FifoLimitIs384Kb)
{
  sim::SimCamera cam;
  EXPECT_EQ(cam.fifoLimitBytes(), 0x60000U);
}

TEST(SimCamera, ReadServesWholeFrameInPieces)
{
  sim::SimCamera cam;
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  const auto size = cam.frameSize();
  ASSERT_TRUE(size.has_value());
  ASSERT_GT(*size, 0U);

  std::vector<std::byte> got;
  std::array<std::byte, 1000> piece{};
  for (;;)
  {
    const auto n = cam.read(piece);
    if (n == 0)
    {
      break;
    }
    EXPECT_LE(n, piece.size());
    got.insert(got.end(), piece.begin(), piece.begin() + static_cast<std::ptrdiff_t>(n));
  }
  EXPECT_EQ(got.size(), *size);
  EXPECT_EQ(got[0], std::byte{0xFF});
  EXPECT_EQ(got[got.size() - 1], std::byte{0xD9});
  EXPECT_EQ(cam.read(piece), 0U);
}

TEST(SimCamera, FrameCounterChangesTheImage)
{
  sim::SimCamera cam;
  const auto a = captureFrame(cam, core::Resolution::VGA_640x480);
  const auto b = captureFrame(cam, core::Resolution::VGA_640x480);
  EXPECT_NE(a, b);
}

} // namespace
