/// @file
/// Pairs RMC and GGA readings into a fix and ages it.

#include "core/gps/gps.hpp"

#include "core/gps/nmea.hpp"
#include "core/hw/byte_stream.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

namespace core
{
namespace
{
/// One day, in ms.
constexpr int64_t DAY_MS{86'400'000};
} // namespace

Gps::Gps(const GpsConfig_t& config, ByteStream& stream) : m_config{config}, m_stream{stream} {}

/// @details
/// A sentence that reports no fix gives no reading, so it does not clear the last fix; only age
/// does. The telescope does not move, so a short dropout does not make its position wrong.
void Gps::step(uint64_t nowUs)
{
  std::array<std::byte, MAX_GPS_BYTES_PER_STEP> buffer{};
  const std::size_t count{m_stream.read(buffer)};
  for (const std::byte byte : std::span{buffer}.first(count))
  {
    const std::optional<NmeaReading> reading{m_parser.feed(static_cast<char>(byte))};
    if (!reading)
    {
      continue;
    }
    if (const auto* rmc{std::get_if<RmcReading_t>(&*reading)})
    {
      m_rmc = *rmc;
    }
    else if (const auto* gga{std::get_if<GgaReading_t>(&*reading)})
    {
      m_gga = *gga;
    }
    pairReadings(nowUs);
  }

  if (m_fix)
  {
    m_fix->ageUs = nowUs - m_receivedUs;
    if (m_fix->ageUs > m_config.staleTimeoutUs)
    {
      m_fix.reset();
    }
  }
}

/// @details
/// A receiver that keeps repeating one second is not refreshing its position, so that second
/// counts once and the fix goes stale.
void Gps::pairReadings(uint64_t nowUs)
{
  if (!m_rmc || !m_gga || m_rmc->utcUnixMs % DAY_MS != m_gga->timeOfDayMs ||
      m_rmc->utcUnixMs == m_lastUtc)
  {
    return;
  }
  m_fix = GpsFix_t{.latDeg = m_rmc->latDeg,
                   .lonDeg = m_rmc->lonDeg,
                   .altM = m_gga->altM,
                   .utcUnixMs = m_rmc->utcUnixMs,
                   .ageUs = 0};
  m_lastUtc = m_rmc->utcUnixMs;
  m_receivedUs = nowUs;
}

} // namespace core
