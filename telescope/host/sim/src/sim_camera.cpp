/// @file
/// The simulated camera.

#include "sim/sim_camera.hpp"

#include "core/hw/camera_sensor.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numbers>
#include <optional>
#include <random>
#include <span>
#include <utility>
#include <vector>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

namespace sim
{

namespace
{

constexpr core::CameraLimits_t LIMITS{
    .exposureMinUs = 50, .exposureMaxUs = 33000, .gainMax = 32.0F};
constexpr std::size_t FIFO_LIMIT_BYTES = 0x5FFFF + 1;
constexpr int JPEG_QUALITY = 80;
constexpr int COUNTER_BITS = 16;
constexpr int COUNTER_CELL = 8; ///< Counter block size, in pixels.
constexpr uint8_t COUNTER_LEVEL = 200;
constexpr double LIVE_VIEW_HEIGHT = 480.0; ///< The height the blur is given for, in pixels.
constexpr double LIVE_VIEW_WIDTH = 640.0;  ///< Its width.
constexpr double MIN_BLUR_PX = 0.5;        ///< A smaller blur stays within a pixel.
constexpr double STAR_RADIUS_PX = 1.5;     ///< Radius of a star in focus, in live-view pixels.

/// @return the frame's width and height.
struct Dims_t
{
  int width;
  int height;
};

Dims_t dimsOf(core::Resolution res)
{
  return res == core::Resolution::UXGA_1600x1200 ? Dims_t{.width = 1600, .height = 1200}
                                                 : Dims_t{.width = 640, .height = 480};
}

/// stb callback: append the encoded bytes to a vector.
///
/// @param[in,out] context the `std::vector<std::byte>` to append to.
/// @param[in] data the encoded bytes.
/// @param[in] size the number of bytes.
// cppcheck-suppress constParameterCallback ; the signature stb's callback requires.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): the signature stb's callback requires.
void appendBytes(void* context, void* data, int size)
{
  auto* out = static_cast<std::vector<std::byte>*>(context);
  const auto* bytes = static_cast<const std::byte*>(data);
  const std::span<const std::byte> chunk(bytes, static_cast<std::size_t>(size));
  out->insert(out->end(), chunk.begin(), chunk.end());
}

/// The part of a blur circle that the sharp disk fills: the disk's level, blurred, at the
/// blur circle's centre.
///
/// @param[in] distance from the disk's centre, in pixels.
/// @param[in] disk the disk's radius, in pixels.
/// @param[in] blur the blur circle's radius, in pixels, above 0.
///
/// @return 0 to 1.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): local helper; the lengths are named.
double coverage(double distance, double disk, double blur)
{
  if (distance >= disk + blur)
  {
    return 0.0;
  }
  if (distance <= std::abs(disk - blur))
  {
    return std::min(1.0, (disk * disk) / (blur * blur));
  }
  // The overlap of two circles.
  const double d2{distance * distance};
  const double r2{disk * disk};
  const double b2{blur * blur};
  const double diskCos{std::clamp((d2 + r2 - b2) / (2.0 * distance * disk), -1.0, 1.0)};
  const double blurCos{std::clamp((d2 + b2 - r2) / (2.0 * distance * blur), -1.0, 1.0)};
  const double kite{(-distance + disk + blur) * (distance + disk - blur) *
                    (distance - disk + blur) * (distance + disk + blur)};
  const double overlap{(r2 * std::acos(diskCos)) + (b2 * std::acos(blurCos)) -
                       (0.5 * std::sqrt(std::max(0.0, kite)))};
  return overlap / (std::numbers::pi * b2);
}

} // namespace

SimCamera::SimCamera(const CameraParams_t& params, std::function<double()> focusDeg, SkyView sky)
    : m_params{params}, m_focusDeg{std::move(focusDeg)}, m_sky{std::move(sky)}, m_noise{params.seed}
{
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): private; a radius, then a size.
void SimCamera::drawSpot(const Spot_t& spot, double blur, int width)
{
  const auto height = static_cast<int>(m_pixels.size() / static_cast<std::size_t>(width));
  const bool sharp{blur < MIN_BLUR_PX};
  const double reach{sharp ? spot.radius : spot.radius + blur};
  const auto within = [](double pixel, int size)
  {
    return static_cast<int>(std::clamp(pixel, 0.0, static_cast<double>(size)));
  };
  for (int y = within(std::ceil(spot.y - reach), height);
       y < within(std::floor(spot.y + reach) + 1.0, height); ++y)
  {
    for (int x = within(std::ceil(spot.x - reach), width);
         x < within(std::floor(spot.x + reach) + 1.0, width); ++x)
    {
      const double distance{std::hypot(x - spot.x, y - spot.y)};
      double part{distance <= spot.radius ? 1.0 : 0.0};
      if (!sharp)
      {
        part = coverage(distance, spot.radius, blur);
      }
      uint8_t& pixel{m_pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(width)) +
                              static_cast<std::size_t>(x)]};
      pixel = static_cast<uint8_t>(std::lround(std::min(pixel + (part * spot.level), 255.0)));
    }
  }
}

/// @details A star is drawn with the radius `STAR_RADIUS_PX`: no optics make a point of it.
void SimCamera::drawSky(const std::vector<InView_t>& inView, double blur, int width)
{
  const double pxPerDeg{width / m_params.pictureWidthDeg};
  const double zoom{width / LIVE_VIEW_WIDTH};
  const double turn{m_params.pictureRotationDeg * std::numbers::pi / 180.0};
  const std::size_t rows{m_pixels.size() / static_cast<std::size_t>(width)};
  const auto height = static_cast<double>(rows);
  for (const InView_t& target : inView)
  {
    const double right{m_params.mirrored ? -target.rightDeg : target.rightDeg};
    const double across{(right * std::cos(turn)) + (target.upDeg * std::sin(turn))};
    const double up{(target.upDeg * std::cos(turn)) - (right * std::sin(turn))};
    drawSpot({.x = (width / 2.0) + (across * pxPerDeg),
              .y = (height / 2.0) - (up * pxPerDeg),
              .radius = std::max(target.diameterDeg / 2.0 * pxPerDeg, STAR_RADIUS_PX * zoom),
              .level = target.level * m_centreLevel / AUTO_LEVEL},
             std::max(blur, MIN_BLUR_PX), width);
  }
}

void SimCamera::addNoise()
{
  if (m_params.noiseLevels <= 0.0)
  {
    return;
  }
  std::uniform_real_distribution<double> noise{-m_params.noiseLevels, m_params.noiseLevels};
  std::ranges::transform(
      m_pixels, m_pixels.begin(), [this, &noise](uint8_t pixel)
      { return static_cast<uint8_t>(std::clamp(std::lround(pixel + noise(m_noise)), 0L, 255L)); });
}

bool SimCamera::configure(const core::CameraSettings_t& settings)
{
  m_settings = settings;
  m_settings.exposureUs =
      std::clamp(settings.exposureUs, LIMITS.exposureMinUs, LIMITS.exposureMaxUs);
  m_settings.gain = std::clamp(settings.gain, 1.0F, LIMITS.gainMax);
  return true;
}

core::CameraLimits_t SimCamera::limits() const
{
  return LIMITS;
}

bool SimCamera::startCapture(core::Resolution resolution)
{
  const auto [width, height] = dimsOf(resolution);
  if (m_settings.autoExposure)
  {
    m_centreLevel = AUTO_LEVEL;
  }
  else
  {
    const float level =
        LEVEL_PER_MS * static_cast<float>(m_settings.exposureUs) / 1000.0F * m_settings.gain;
    m_centreLevel = static_cast<uint8_t>(std::clamp(level + 0.5F, 0.0F, 255.0F));
  }

  m_pixels.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0);
  double blur{};
  if (m_focusDeg)
  {
    blur = std::abs(m_focusDeg() - m_params.bestFocusDeg) * m_params.blurPxPerDeg * height /
           LIVE_VIEW_HEIGHT;
  }
  const auto inView = m_sky ? m_sky() : std::nullopt;
  if (inView)
  {
    drawSky(*inView, blur, width);
  }
  else
  {
    drawSpot({.x = width / 2.0,
              .y = height / 2.0,
              .radius = height / 8.0,
              .level = static_cast<double>(m_centreLevel)},
             blur, width);
  }
  addNoise();

  // Frame counter: one cell per bit, most significant first, in the top-left corner.
  ++m_frameCounter;
  for (int bit = 0; bit < COUNTER_BITS; ++bit)
  {
    if (((m_frameCounter >> (COUNTER_BITS - 1 - bit)) & 1U) == 0)
    {
      continue;
    }
    for (int y = 0; y < COUNTER_CELL; ++y)
    {
      for (int x = 0; x < COUNTER_CELL; ++x)
      {
        m_pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(width)) +
                 static_cast<std::size_t>((bit * COUNTER_CELL) + x)] = COUNTER_LEVEL;
      }
    }
  }

  m_jpeg.clear();
  m_readPos = 0;
  m_hasFrame = true;
  const bool ok = stbi_write_jpg_to_func(appendBytes, &m_jpeg, width, height, 1, m_pixels.data(),
                                         JPEG_QUALITY) != 0;
  if (!ok)
  {
    m_jpeg.clear();
  }
  return ok;
}

std::optional<std::size_t> SimCamera::frameSize()
{
  if (!m_hasFrame)
  {
    return std::nullopt;
  }
  return m_jpeg.size();
}

std::size_t SimCamera::read(std::span<std::byte> out)
{
  const std::size_t n = std::min(out.size(), m_jpeg.size() - m_readPos);
  std::copy_n(m_jpeg.begin() + static_cast<std::ptrdiff_t>(m_readPos), n, out.begin());
  m_readPos += n;
  return n;
}

std::size_t SimCamera::fifoLimitBytes() const
{
  return FIFO_LIMIT_BYTES;
}

} // namespace sim
