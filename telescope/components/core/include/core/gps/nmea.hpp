/// @file
/// NMEA 0183 parser for the two sentences the GPS component needs: RMC and GGA.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <variant>

namespace core
{

/// Position and UTC from an RMC sentence that reports a valid fix.
struct RmcReading_t
{
  int64_t utcUnixMs{}; ///< UTC as Unix time, in ms.
  double latDeg{};     ///< Latitude, north positive, in degrees.
  double lonDeg{};     ///< Longitude, east positive, in degrees.
};

/// Altitude from a GGA sentence that reports a measured fix.
struct GgaReading_t
{
  uint32_t timeOfDayMs{}; ///< UTC time since midnight, in ms.
  double altM{};          ///< Altitude above mean sea level, in m.
};

/// What one sentence gives.
using NmeaReading = std::variant<RmcReading_t, GgaReading_t>;

/// Turns a stream of NMEA bytes into readings.
///
/// Everything else is dropped: other sentences, sentences without a fix, values out of range,
/// and any sentence whose checksum is missing or wrong.
class NmeaParser
{
public:
  /// Take in the next byte.
  ///
  /// @param[in] ch the byte.
  ///
  /// @return a reading if this byte, the line end, completes a valid sentence.
  [[nodiscard]] std::optional<NmeaReading> feed(char ch);

private:
  /// Longest sentence kept, without `$` and the line end. The standard allows 79; some
  /// receivers send a few more.
  static constexpr std::size_t MAX_SENTENCE{96};

  std::array<char, MAX_SENTENCE> m_buffer{}; ///< The sentence so far, without `$`.
  std::size_t m_size{};                      ///< Bytes used in `m_buffer`.
  bool m_inSentence{};                       ///< True from `$` to the line end or an overflow.
};

} // namespace core
