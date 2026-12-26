/// @file
/// The simulated GPS receiver.

#include "sim/gps_stream.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <string_view>

namespace sim
{

namespace
{

/// Bits per byte on the line, 8N1: start, eight data, stop.
constexpr uint64_t BITS_PER_BYTE{10};

/// µs per second.
constexpr uint64_t US_PER_SEC{1'000'000};

/// ms per second.
constexpr int64_t MS_PER_SEC{1000};

/// @param[in] unixMs a UTC time, as Unix ms.
/// @return the first whole UTC second at or after it, as Unix s.
int64_t firstWholeSecond(int64_t unixMs)
{
  return (unixMs + MS_PER_SEC - 1) / MS_PER_SEC;
}

/// A latitude or longitude in units of 1e-5 arcminute, the precision sent.
constexpr double UNITS_PER_DEG{60.0 * 100'000.0};

/// @param[in] body the text between `$` and `*`.
/// @return the complete sentence, with its checksum and line end.
std::string sentence(std::string_view body)
{
  const unsigned checksum{std::ranges::fold_left(body, 0U, [](unsigned sum, char ch)
                                                 { return sum ^ static_cast<unsigned char>(ch); })};
  return std::format("${}*{:02X}\r\n", body, checksum);
}

/// @param[in] angleDeg a latitude or longitude, in degrees.
/// @param[in] degreeDigits digits of whole degrees: 2 for latitude, 3 for longitude.
/// @param[in] positive the hemisphere letter for positive angles.
/// @param[in] negative the hemisphere letter for negative angles.
/// @return the angle and its hemisphere as NMEA fields: `dddmm.mmmmm,H`.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): local helper; the letters are named.
std::string angleFields(double angleDeg, int degreeDigits, char positive, char negative)
{
  const auto units{static_cast<int64_t>(std::llround(std::abs(angleDeg) * UNITS_PER_DEG))};
  const auto perDeg{static_cast<int64_t>(UNITS_PER_DEG)};
  const int64_t wholeDeg{units / perDeg};
  const int64_t minuteUnits{units % perDeg};
  // Not a `{:0{}}` width: clang-tidy cannot evaluate GCC 15's check of it.
  const std::string degrees{degreeDigits == 3 ? std::format("{:03}", wholeDeg)
                                              : std::format("{:02}", wholeDeg)};
  return std::format("{}{:02}.{:05},{}", degrees, minuteUnits / 100'000, minuteUnits % 100'000,
                     angleDeg < 0.0 ? negative : positive);
}

} // namespace

GpsModel::GpsModel(const GpsParams_t& params, int64_t utcAtZeroUnixMs)
    : m_params{params}, m_utcAtZeroUnixMs{utcAtZeroUnixMs},
      m_nextSec{firstWholeSecond(utcAtZeroUnixMs)}
{
}

std::size_t GpsModel::read(uint64_t nowUs, std::span<std::byte> out)
{
  advance(nowUs);
  const std::size_t count{std::min(out.size(), m_rx.size())};
  for (std::byte& byte : out.first(count))
  {
    byte = static_cast<std::byte>(m_rx.front());
    m_rx.pop_front();
  }
  return count;
}

std::string GpsModel::sentences(int64_t utcUnixSec, bool fixed) const
{
  const std::chrono::sys_seconds utc{std::chrono::seconds{utcUnixSec}};
  const std::chrono::sys_days day{std::chrono::floor<std::chrono::days>(utc)};
  const std::chrono::year_month_day date{day};
  const std::chrono::hh_mm_ss timeOfDay{utc - day};
  const std::string time{std::format("{:02}{:02}{:02}.00", timeOfDay.hours().count(),
                                     timeOfDay.minutes().count(), timeOfDay.seconds().count())};
  const std::string dateField{std::format("{:02}{:02}{:02}", static_cast<unsigned>(date.day()),
                                          static_cast<unsigned>(date.month()),
                                          static_cast<int>(date.year()) % 100)};
  if (!fixed)
  {
    return sentence(std::format("GNGGA,{},,,,,0,00,99.99,,,,,,", time)) +
           sentence(std::format("GNRMC,{},V,,,,,,,{},,,N", time, dateField));
  }
  const std::string lat{angleFields(m_params.latDeg, 2, 'N', 'S')};
  const std::string lon{angleFields(m_params.lonDeg, 3, 'E', 'W')};
  return sentence(std::format("GNGGA,{},{},{},1,08,1.00,{:.1f},M,0.0,M,,", time, lat, lon,
                              m_params.altM)) +
         sentence(std::format("GNRMC,{},A,{},{},0.000,,{},,,A", time, lat, lon, dateField));
}

/// @details
/// The bytes of one second's sentences arrive one per byte time from the start of that
/// second. A buffer that is full drops what arrives, as the UART driver does.
void GpsModel::advance(uint64_t nowUs)
{
  nowUs = std::max(nowUs, m_lastUs);
  m_lastUs = nowUs;
  for (;;)
  {
    if (m_sent < m_burst.size())
    {
      const uint64_t arrived{std::min<uint64_t>(
          m_burst.size(), (nowUs - m_burstStartUs) * m_params.baud / BITS_PER_BYTE / US_PER_SEC)};
      for (; m_sent < arrived; ++m_sent)
      {
        if (m_rx.size() < m_params.rxBufferBytes)
        {
          m_rx.push_back(m_burst.at(m_sent));
        }
      }
      if (m_sent < m_burst.size())
      {
        return;
      }
    }
    const uint64_t nextStartUs{startUs(m_nextSec)};
    if (nowUs < nextStartUs)
    {
      return;
    }
    const bool fixed{fixedAt(nextStartUs)};
    m_burst = sentences(m_nextSec, fixed);
    m_burstStartUs = nextStartUs;
    m_sent = 0;
    ++m_nextSec;
  }
}

void GpsModel::setFixEnabled(bool enabled)
{
  m_params.neverFix = !enabled;
}

bool GpsModel::fixedAt(uint64_t nowUs) const
{
  return !m_params.neverFix && nowUs >= m_params.timeToFixUs;
}

uint64_t GpsModel::startUs(int64_t utcUnixSec) const
{
  const int64_t sinceZeroMs{(utcUnixSec * MS_PER_SEC) - m_utcAtZeroUnixMs};
  return sinceZeroMs <= 0 ? 0 : static_cast<uint64_t>(sinceZeroMs) * 1000;
}

namespace
{

/// @param[in] clock the telescope clock.
/// @return the host's UTC at telescope time 0, as Unix time, in ms.
int64_t utcAtZeroUnixMs(const Clock& clock)
{
  const auto nowMs{std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::system_clock::now().time_since_epoch())};
  return nowMs.count() - static_cast<int64_t>(clock.nowUs() / 1000);
}

} // namespace

SimGpsStream::SimGpsStream(const Clock& clock, const GpsParams_t& params)
    : m_clock{clock}, m_model{params, utcAtZeroUnixMs(clock)}
{
}

std::size_t SimGpsStream::read(std::span<std::byte> out)
{
  const std::scoped_lock lock{m_mutex};
  return m_model.read(m_clock.nowUs(), out);
}

void SimGpsStream::setFixEnabled(bool enabled)
{
  const std::scoped_lock lock{m_mutex};
  m_model.setFixEnabled(enabled);
}

bool SimGpsStream::hasFix()
{
  const std::scoped_lock lock{m_mutex};
  return m_model.fixedAt(m_clock.nowUs());
}

} // namespace sim
