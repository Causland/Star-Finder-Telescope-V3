/// @file
/// The simulated camera.

#include "sim/sim_camera.hpp"

#include "core/hw/camera_sensor.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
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

} // namespace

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
  const int cx = width / 2;
  const int cy = height / 2;
  const int radius = height / 8;
  for (int y = cy - radius; y <= cy + radius; ++y)
  {
    for (int x = cx - radius; x <= cx + radius; ++x)
    {
      if (((x - cx) * (x - cx)) + ((y - cy) * (y - cy)) <= radius * radius)
      {
        m_pixels[(static_cast<std::size_t>(y) * static_cast<std::size_t>(width)) +
                 static_cast<std::size_t>(x)] = m_centreLevel;
      }
    }
  }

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
