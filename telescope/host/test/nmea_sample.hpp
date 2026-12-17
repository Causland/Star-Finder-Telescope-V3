/// @file
/// NMEA sentences for tests.

#pragma once

#include <algorithm>
#include <format>
#include <string>
#include <string_view>

namespace test
{

/// A complete NMEA line with a correct checksum.
///
/// @param[in] body the text between `$` and `*`.
///
/// @return the line, ending in CR LF.
inline std::string nmea(std::string_view body)
{
  const unsigned checksum{std::ranges::fold_left(body, 0U, [](unsigned sum, char ch)
                                                 { return sum ^ static_cast<unsigned char>(ch); })};
  return std::format("${}*{:02X}\r\n", body, checksum);
}

/// Position at 2026-12-15 03:12:45 UTC. The checksum was computed outside this project.
inline constexpr std::string_view RMC{
    "$GNRMC,031245.00,A,5128.60000,N,00000.30000,W,0.012,,151226,,,A*76\r\n"};

/// Altitude at the same second as `RMC`. The checksum was computed outside this project.
inline constexpr std::string_view GGA{
    "$GNGGA,031245.00,5128.60000,N,00000.30000,W,1,08,1.01,46.9,M,45.4,M,,*6C\r\n"};

} // namespace test
