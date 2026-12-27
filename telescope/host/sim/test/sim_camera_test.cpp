/// @file
/// Tests for sim::SimCamera.

#include "core/hw/camera_sensor.hpp"
#include "sim/sim_camera.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <numeric>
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

/// A camera in best focus at 40°, blurred by 0.25 px for each degree away from it.
constexpr sim::CameraParams_t BLURRING{.bestFocusDeg = 40.0, .blurPxPerDeg = 0.25};

/// Render one frame at a focus angle and measure the middle row's left edge.
///
/// @param[in] focusDeg the focus angle, in degrees.
/// @param[in] res the frame's resolution.
/// @param[in] width the frame's width, in pixels.
///
/// @return how many pixels of the edge are neither black nor at the disk's level.
std::ptrdiff_t edgeWidth(double focusDeg, core::Resolution res, std::size_t width)
{
  sim::SimCamera cam{BLURRING, [focusDeg] { return focusDeg; }};
  EXPECT_TRUE(cam.startCapture(res));
  const auto pixels = cam.pixels();
  const auto row = pixels.subspan((pixels.size() / width / 2) * width, width / 2);
  return std::ranges::count_if(row, [&cam](uint8_t level)
                               { return level != 0 && level != cam.lastCentreLevel(); });
}

TEST(SimCamera, BlurGrowsWithTheDistanceFromBestFocus)
{
  constexpr auto VGA = core::Resolution::VGA_640x480;
  EXPECT_EQ(edgeWidth(40.0, VGA, 640), 0);
  // The edge is spread over the blur's diameter; its faint ends round to the full levels.
  EXPECT_NEAR(static_cast<double>(edgeWidth(60.0, VGA, 640)), 10.0, 2.0);
  EXPECT_NEAR(static_cast<double>(edgeWidth(20.0, VGA, 640)), 10.0, 2.0);
  EXPECT_NEAR(static_cast<double>(edgeWidth(100.0, VGA, 640)), 30.0, 4.0);
}

TEST(SimCamera, APhotoBlursInProportion)
{
  EXPECT_NEAR(static_cast<double>(edgeWidth(60.0, core::Resolution::UXGA_1600x1200, 1600)), 25.0,
              4.0);
}

TEST(SimCamera, BlurKeepsTheLight)
{
  const auto light = [](double focusDeg)
  {
    sim::SimCamera cam{BLURRING, [focusDeg] { return focusDeg; }};
    EXPECT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
    // Without the frame counter's rows.
    const auto pixels = cam.pixels().subspan(std::size_t{640} * 8);
    return std::accumulate(pixels.begin(), pixels.end(), 0.0);
  };
  EXPECT_NEAR(light(80.0) / light(40.0), 1.0, 0.01);
  // Blurred by more than the disk's own radius.
  EXPECT_NEAR(light(400.0) / light(40.0), 1.0, 0.02);
}

TEST(SimCamera, NoiseSpreadsThePixels)
{
  sim::SimCamera cam{{.noiseLevels = 4.0}, [] { return 0.0; }};
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  const std::vector<uint8_t> first{cam.pixels().begin(), cam.pixels().end()};
  EXPECT_LE(first.at(first.size() - 1), 4);
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  const auto changed = std::ranges::mismatch(first, cam.pixels()).in1;
  EXPECT_NE(changed, first.end());
}

/// The middle of the light in the live view, and how much light there is.
struct Light_t
{
  double x;     ///< Pixels right of the picture's middle.
  double y;     ///< Pixels below the picture's middle.
  double total; ///< Sum of all levels.
};

/// Photograph a sky.
///
/// @param[in] params the camera.
/// @param[in] inView what is in front of the tube.
Light_t photograph(const sim::CameraParams_t& params, const std::vector<sim::InView_t>& inView)
{
  sim::SimCamera cam{params, [] { return 0.0; }, [inView] { return inView; }};
  EXPECT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  Light_t light{};
  // Without the frame counter's rows.
  for (std::size_t i = std::size_t{640} * 8; i < cam.pixels().size(); ++i)
  {
    const double level = cam.pixels()[i];
    const std::size_t row = i / 640;
    light.x += level * (static_cast<double>(i % 640) - 320.0);
    light.y += level * (static_cast<double>(row) - 240.0);
    light.total += level;
  }
  light.x /= std::max(light.total, 1.0);
  light.y /= std::max(light.total, 1.0);
  return light;
}

TEST(SimCamera, DrawsTheSkyWhereItIs)
{
  const std::vector<sim::InView_t> moon{
      {.rightDeg = 0.5, .upDeg = 0.25, .diameterDeg = 0.5, .level = 200.0}};
  // 640 px over 2 degrees: 320 px a degree.
  const Light_t plain{photograph({.pictureWidthDeg = 2.0}, moon)};
  EXPECT_NEAR(plain.x, 160.0, 0.5);
  EXPECT_NEAR(plain.y, -80.0, 0.5);
  EXPECT_NEAR(plain.total, 200.0 * std::numbers::pi * 80.0 * 80.0, 60'000.0);

  const Light_t mirrored{photograph({.pictureWidthDeg = 2.0, .mirrored = true}, moon)};
  EXPECT_NEAR(mirrored.x, -160.0, 0.5);
  EXPECT_NEAR(mirrored.y, -80.0, 0.5);

  // Turned by 90 degrees, up is on the right and right is down.
  const Light_t turned{photograph({.pictureWidthDeg = 2.0, .pictureRotationDeg = 90.0}, moon)};
  EXPECT_NEAR(turned.x, 80.0, 0.5);
  EXPECT_NEAR(turned.y, 160.0, 0.5);
}

TEST(SimCamera, AnEmptyPartOfTheSkyIsBlack)
{
  EXPECT_EQ(photograph({}, {}).total, 0.0);
  EXPECT_EQ(photograph({}, {{.rightDeg = 5.0, .diameterDeg = 0.5, .level = 200.0}}).total, 0.0);
}

TEST(SimCamera, AStarShowsWithoutADiameterAndFadesWithTheExposure)
{
  const std::vector<sim::InView_t> star{{.level = 100.0}};
  EXPECT_GT(photograph({}, star).total, 300.0);

  sim::SimCamera cam{{}, [] { return 0.0; }, [&star] { return std::optional{star}; }};
  ASSERT_TRUE(cam.configure({.autoExposure = false, .exposureUs = 100, .gain = 1.0F}));
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  EXPECT_LE(cam.pixels()[(std::size_t{640} * 240) + 320], 2);
}

TEST(SimCamera, WithoutASkyTheDiskStays)
{
  sim::SimCamera cam{{},
                     [] { return 0.0; },
                     []() -> std::optional<std::vector<sim::InView_t>> { return std::nullopt; }};
  ASSERT_TRUE(cam.startCapture(core::Resolution::VGA_640x480));
  EXPECT_EQ(cam.pixels()[(std::size_t{640} * 240) + 320], sim::SimCamera::AUTO_LEVEL);
}

} // namespace
