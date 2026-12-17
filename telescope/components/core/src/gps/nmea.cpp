/// @file
/// NMEA sentence framing, checksum, and field parsing.

#include "core/gps/nmea.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

namespace core
{
namespace
{
/// Most digits accepted in one number; keeps the integer arithmetic below from overflowing.
constexpr std::size_t MAX_DIGITS{15};

/// An unsigned decimal number, kept exact: `digits / scale`.
struct Decimal_t
{
  int64_t digits{}; ///< All digits as one integer.
  int64_t scale{1}; ///< Ten to the number of digits after the point.
};

/// Parse an unsigned decimal number.
///
/// @param[in] text the field, digits with at most one point.
///
/// @return the number, or `std::nullopt` if there are no digits, too many, or other characters.
std::optional<Decimal_t> parseDecimal(std::string_view text)
{
  Decimal_t number;
  std::size_t digits{};
  bool afterPoint{};
  for (const char ch : text)
  {
    if (ch == '.' && !afterPoint)
    {
      afterPoint = true;
      continue;
    }
    if (ch < '0' || ch > '9' || digits == MAX_DIGITS)
    {
      return std::nullopt;
    }
    ++digits;
    number.digits = (number.digits * 10) + (ch - '0');
    if (afterPoint)
    {
      number.scale *= 10;
    }
  }
  if (digits == 0)
  {
    return std::nullopt;
  }
  return number;
}

/// Parse one hexadecimal digit.
///
/// @param[in] ch the character.
///
/// @return its value, or `std::nullopt` if it is not a hexadecimal digit.
std::optional<unsigned> parseHexDigit(char ch)
{
  if (ch >= '0' && ch <= '9')
  {
    return static_cast<unsigned>(ch - '0');
  }
  if (ch >= 'A' && ch <= 'F')
  {
    return static_cast<unsigned>(ch - 'A') + 10U;
  }
  if (ch >= 'a' && ch <= 'f')
  {
    return static_cast<unsigned>(ch - 'a') + 10U;
  }
  return std::nullopt;
}

/// Get one comma-separated field.
///
/// @param[in] body the sentence without its checksum.
/// @param[in] index the field's index; 0 is the sentence ID.
///
/// @return the field, empty if it is blank or missing.
std::string_view field(std::string_view body, std::size_t index)
{
  for (; index > 0; --index)
  {
    const std::size_t comma{body.find(',')};
    if (comma == std::string_view::npos)
    {
      return {};
    }
    body.remove_prefix(comma + 1);
  }
  return body.substr(0, body.find(','));
}

/// Parse a UTC time of day.
///
/// @param[in] text the field, `hhmmss` with optional decimals.
///
/// @return the time since midnight, in ms, or `std::nullopt` if it is not a time.
std::optional<uint32_t> parseTimeOfDayMs(std::string_view text)
{
  const std::optional<Decimal_t> number{parseDecimal(text)};
  if (!number)
  {
    return std::nullopt;
  }
  const int64_t whole{number->digits / number->scale};
  const int64_t hours{whole / 10'000};
  const int64_t minutes{whole / 100 % 100};
  const int64_t seconds{whole % 100};
  if (hours > 23 || minutes > 59 || seconds > 59)
  {
    return std::nullopt;
  }
  const int64_t fractionMs{number->digits % number->scale * 1000 / number->scale};
  return static_cast<uint32_t>((((((hours * 60) + minutes) * 60) + seconds) * 1000) + fractionMs);
}

/// Parse a UTC date.
///
/// @param[in] text the field, `ddmmyy`; the year is 20yy.
///
/// @return the date, or `std::nullopt` if it is not in the calendar.
std::optional<std::chrono::sys_days> parseDate(std::string_view text)
{
  const std::optional<Decimal_t> number{parseDecimal(text)};
  if (!number || number->scale != 1 || text.size() != 6)
  {
    return std::nullopt;
  }
  const std::chrono::year_month_day date{
      std::chrono::year{static_cast<int>(2000 + (number->digits % 100))},
      std::chrono::month{static_cast<unsigned>(number->digits / 100 % 100)},
      std::chrono::day{static_cast<unsigned>(number->digits / 10'000)}};
  if (!date.ok())
  {
    return std::nullopt;
  }
  return std::chrono::sys_days{date};
}

/// The hemisphere letters and range of a latitude or longitude.
struct AngleKind_t
{
  char positive{};   ///< Letter of the positive hemisphere.
  char negative{};   ///< Letter of the negative hemisphere.
  double limitDeg{}; ///< Largest valid magnitude, in degrees.
};

constexpr AngleKind_t LATITUDE{.positive = 'N', .negative = 'S', .limitDeg = 90.0};
constexpr AngleKind_t LONGITUDE{.positive = 'E', .negative = 'W', .limitDeg = 180.0};

/// Parse the latitude or longitude that starts at a field.
///
/// @param[in] body the sentence without its checksum.
/// @param[in] index the index of the angle, degrees and two digits of whole minutes run
///            together (`dddmm.mmmm`); the hemisphere is the field after it.
/// @param[in] kind latitude or longitude.
///
/// @return the signed angle, in degrees, or `std::nullopt` if either field is not valid.
std::optional<double> parseAngleDeg(std::string_view body, std::size_t index,
                                    const AngleKind_t& kind)
{
  const std::optional<Decimal_t> number{parseDecimal(field(body, index))};
  const std::string_view hemisphere{field(body, index + 1)};
  if (!number || hemisphere.size() != 1 ||
      (hemisphere.front() != kind.positive && hemisphere.front() != kind.negative))
  {
    return std::nullopt;
  }
  const int64_t wholeDeg{number->digits / number->scale / 100};
  const double minutes{static_cast<double>(number->digits - (wholeDeg * 100 * number->scale)) /
                       static_cast<double>(number->scale)};
  const double angleDeg{static_cast<double>(wholeDeg) + (minutes / 60.0)};
  if (minutes >= 60.0 || angleDeg > kind.limitDeg)
  {
    return std::nullopt;
  }
  return hemisphere.front() == kind.negative ? -angleDeg : angleDeg;
}

/// Parse an RMC sentence.
///
/// @param[in] body the sentence without its checksum.
///
/// @return its reading, or `std::nullopt` if it has no valid fix.
std::optional<NmeaReading> parseRmc(std::string_view body)
{
  const std::optional<uint32_t> timeOfDayMs{parseTimeOfDayMs(field(body, 1))};
  const std::optional<double> latDeg{parseAngleDeg(body, 3, LATITUDE)};
  const std::optional<double> lonDeg{parseAngleDeg(body, 5, LONGITUDE)};
  const std::optional<std::chrono::sys_days> date{parseDate(field(body, 9))};
  if (field(body, 2) != "A" || !timeOfDayMs || !latDeg || !lonDeg || !date)
  {
    return std::nullopt;
  }
  const std::chrono::milliseconds midnight{date->time_since_epoch()};
  return RmcReading_t{
      .utcUnixMs = midnight.count() + *timeOfDayMs, .latDeg = *latDeg, .lonDeg = *lonDeg};
}

/// Parse a GGA sentence.
///
/// @param[in] body the sentence without its checksum.
///
/// @return its reading, or `std::nullopt` if it has no measured fix.
std::optional<NmeaReading> parseGga(std::string_view body)
{
  // 1 to 5 are measured fixes; 0 is none, 6 and up are estimated, manual, or simulated.
  const std::string_view quality{field(body, 6)};
  const bool measured{quality.size() == 1 && quality.front() >= '1' && quality.front() <= '5'};

  std::string_view altitude{field(body, 9)};
  const bool belowSea{altitude.starts_with('-')};
  if (belowSea)
  {
    altitude.remove_prefix(1);
  }

  const std::optional<uint32_t> timeOfDayMs{parseTimeOfDayMs(field(body, 1))};
  const std::optional<Decimal_t> magnitude{parseDecimal(altitude)};
  if (!measured || !timeOfDayMs || !magnitude)
  {
    return std::nullopt;
  }
  const double altM{static_cast<double>(magnitude->digits) / static_cast<double>(magnitude->scale)};
  return GgaReading_t{.timeOfDayMs = *timeOfDayMs, .altM = belowSea ? -altM : altM};
}

/// Check a sentence's checksum and remove it.
///
/// @param[in] sentence the sentence, without `$` and the line end.
///
/// @return the text before `*`, or `std::nullopt` if the checksum is missing or wrong.
std::optional<std::string_view> checkedBody(std::string_view sentence)
{
  const std::size_t star{sentence.find('*')};
  if (star == std::string_view::npos || sentence.size() != star + 3)
  {
    return std::nullopt;
  }
  const std::optional<unsigned> high{parseHexDigit(sentence[star + 1])};
  const std::optional<unsigned> low{parseHexDigit(sentence[star + 2])};
  const std::string_view body{sentence.substr(0, star)};
  const unsigned checksum{std::ranges::fold_left(body, 0U, [](unsigned sum, char ch)
                                                 { return sum ^ static_cast<unsigned char>(ch); })};
  if (!high || !low || checksum != ((*high << 4U) | *low))
  {
    return std::nullopt;
  }
  return body;
}

/// Parse a complete sentence.
///
/// @param[in] sentence the sentence, without `$` and the line end.
///
/// @return its reading, or `std::nullopt` if it gives none.
std::optional<NmeaReading> parseSentence(std::string_view sentence)
{
  const std::optional<std::string_view> body{checkedBody(sentence)};
  if (!body)
  {
    return std::nullopt;
  }
  // Two characters of talker (GP, GN, ...), then three of sentence type.
  const std::string_view id{field(*body, 0)};
  if (id.size() != 5)
  {
    return std::nullopt;
  }
  if (id.ends_with("RMC"))
  {
    return parseRmc(*body);
  }
  if (id.ends_with("GGA"))
  {
    return parseGga(*body);
  }
  return std::nullopt;
}
} // namespace

/// @details
/// `$` always starts over, so a sentence that lost its end costs only itself. A line longer
/// than the buffer is ignored up to the next `$`.
std::optional<NmeaReading> NmeaParser::feed(char ch)
{
  if (ch == '$')
  {
    m_size = 0;
    m_inSentence = true;
    return std::nullopt;
  }
  if (!m_inSentence)
  {
    return std::nullopt;
  }
  if (ch == '\r' || ch == '\n')
  {
    m_inSentence = false;
    return parseSentence({m_buffer.data(), m_size});
  }
  if (m_size == m_buffer.size())
  {
    m_inSentence = false;
    return std::nullopt;
  }
  m_buffer.at(m_size) = ch;
  ++m_size;
  return std::nullopt;
}

} // namespace core
