/// @file
/// NMEA parser: RMC and GGA values, and everything that must not give a reading.

#include "core/gps/nmea.hpp"
#include "nmea_sample.hpp"

#include <gtest/gtest.h>

#include <format>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace
{

using core::GgaReading_t;
using core::NmeaParser;
using core::NmeaReading;
using core::RmcReading_t;

/// Largest accepted error of a parsed angle, in degrees.
constexpr double ANGLE_TOLERANCE_DEG{1e-7};

/// Feed text to a parser.
///
/// @param[in,out] parser the parser.
/// @param[in] text the bytes to feed.
///
/// @return every reading the parser returned, in order.
std::vector<NmeaReading> feedAll(NmeaParser& parser, std::string_view text)
{
  std::vector<NmeaReading> readings;
  for (const char ch : text)
  {
    if (const std::optional<NmeaReading> reading{parser.feed(ch)})
    {
      readings.push_back(*reading);
    }
  }
  return readings;
}

/// Feed text to a new parser.
///
/// @param[in] text the bytes to feed.
///
/// @return every reading the parser returned, in order.
std::vector<NmeaReading> parse(std::string_view text)
{
  NmeaParser parser;
  return feedAll(parser, text);
}

/// The fields of an RMC sentence the parser reads; valid unless a test changes one.
struct RmcFields_t
{
  std::string time{"031245.00"};  ///< hhmmss.ss.
  std::string lat{"5128.60000"};  ///< ddmm.mmmmm.
  std::string ns{"N"};            ///< Latitude hemisphere.
  std::string lon{"00000.30000"}; ///< dddmm.mmmmm.
  std::string ew{"W"};            ///< Longitude hemisphere.
  std::string date{"151226"};     ///< ddmmyy.
};

/// A complete RMC line with a correct checksum.
///
/// @param[in] fields the field values.
///
/// @return the line.
std::string rmcLine(const RmcFields_t& fields)
{
  return test::nmea(std::format("GNRMC,{},A,{},{},{},{},0.012,,{},,,A", fields.time, fields.lat,
                                fields.ns, fields.lon, fields.ew, fields.date));
}

TEST(NmeaParser, ParsesRmc)
{
  NmeaParser parser;
  const std::string_view sentence{test::RMC.substr(0, test::RMC.size() - 2)};
  ASSERT_TRUE(feedAll(parser, sentence).empty());

  const std::vector<NmeaReading> readings{feedAll(parser, "\r\n")};
  ASSERT_EQ(readings.size(), 1U);
  const auto* rmc{std::get_if<RmcReading_t>(&readings.front())};
  ASSERT_NE(rmc, nullptr);
  EXPECT_EQ(rmc->utcUnixMs, 1'797'304'365'000);
  EXPECT_NEAR(rmc->latDeg, 51.4766667, ANGLE_TOLERANCE_DEG);
  EXPECT_NEAR(rmc->lonDeg, -0.005, ANGLE_TOLERANCE_DEG);
}

TEST(NmeaParser, ParsesGga)
{
  const std::vector<NmeaReading> readings{parse(test::GGA)};
  ASSERT_EQ(readings.size(), 1U);
  const auto* gga{std::get_if<GgaReading_t>(&readings.front())};
  ASSERT_NE(gga, nullptr);
  EXPECT_EQ(gga->timeOfDayMs, 11'565'000U);
  EXPECT_NEAR(gga->altM, 46.9, 1e-9);
}

TEST(NmeaParser, ParsesAltitudeBelowSeaLevel)
{
  const std::vector<NmeaReading> readings{
      parse(test::nmea("GNGGA,031245.00,5128.60000,N,00000.30000,W,1,08,1.01,-12.5,M,45.4,M,,"))};
  ASSERT_EQ(readings.size(), 1U);
  const auto* gga{std::get_if<GgaReading_t>(&readings.front())};
  ASSERT_NE(gga, nullptr);
  EXPECT_NEAR(gga->altM, -12.5, 1e-9);
}

TEST(NmeaParser, SouthAndEastSigns)
{
  const std::vector<NmeaReading> readings{
      parse(rmcLine({.lat = "3351.50000", .ns = "S", .lon = "15112.75000", .ew = "E"}))};
  ASSERT_EQ(readings.size(), 1U);
  const auto* rmc{std::get_if<RmcReading_t>(&readings.front())};
  ASSERT_NE(rmc, nullptr);
  EXPECT_NEAR(rmc->latDeg, -33.8583333, ANGLE_TOLERANCE_DEG);
  EXPECT_NEAR(rmc->lonDeg, 151.2125, ANGLE_TOLERANCE_DEG);
}

TEST(NmeaParser, AcceptsAnyTalker)
{
  const std::string rmc{
      test::nmea("GPRMC,031245.00,A,5128.60000,N,00000.30000,W,0.012,,151226,,,A")};
  const std::string gga{
      test::nmea("GPGGA,031245.00,5128.60000,N,00000.30000,W,1,08,1.01,46.9,M,45.4,M,,")};
  const std::vector<NmeaReading> readings{parse(rmc + gga)};
  ASSERT_EQ(readings.size(), 2U);
  EXPECT_TRUE(std::holds_alternative<RmcReading_t>(readings[0]));
  EXPECT_TRUE(std::holds_alternative<GgaReading_t>(readings[1]));
}

TEST(NmeaParser, LeapDayAndFraction)
{
  const std::vector<NmeaReading> readings{parse(rmcLine({.time = "235959.50", .date = "290228"}))};
  ASSERT_EQ(readings.size(), 1U);
  const auto* rmc{std::get_if<RmcReading_t>(&readings.front())};
  ASSERT_NE(rmc, nullptr);
  EXPECT_EQ(rmc->utcUnixMs, 1'835'481'599'500);
}

TEST(NmeaParser, RejectsNoFix)
{
  EXPECT_TRUE(parse("$GNRMC,031244.00,V,,,,,,,151226,,,N*60\r\n").empty());
  EXPECT_TRUE(parse("$GNGGA,031244.00,,,,,0,00,99.99,,,,,,*78\r\n").empty());
}

TEST(NmeaParser, RejectsEstimatedPosition)
{
  EXPECT_TRUE(
      parse(test::nmea("GNGGA,031245.00,5128.60000,N,00000.30000,W,6,08,1.01,46.9,M,45.4,M,,"))
          .empty());
}

TEST(NmeaParser, RejectsBadChecksum)
{
  const std::string body{test::RMC.substr(0, test::RMC.find('*'))};
  ASSERT_EQ(parse(body + "*76\r\n").size(), 1U);
  EXPECT_TRUE(parse(body + "*77\r\n").empty());
  EXPECT_TRUE(parse(body + "\r\n").empty());
  EXPECT_TRUE(parse(body + "*7G\r\n").empty());
}

TEST(NmeaParser, RejectsOutOfRange)
{
  ASSERT_EQ(parse(rmcLine({})).size(), 1U);
  EXPECT_TRUE(parse(rmcLine({.lat = "9100.0"})).empty());
  EXPECT_TRUE(parse(rmcLine({.lon = "18100.0"})).empty());
  EXPECT_TRUE(parse(rmcLine({.lat = "5160.0"})).empty());
  EXPECT_TRUE(parse(rmcLine({.time = "250000.00"})).empty());
  EXPECT_TRUE(parse(rmcLine({.time = "031260.00"})).empty());
  EXPECT_TRUE(parse(rmcLine({.date = "310226"})).empty());
  EXPECT_TRUE(parse(rmcLine({.date = "151326"})).empty());
  EXPECT_TRUE(parse(rmcLine({.ns = "X"})).empty());
  EXPECT_TRUE(parse(rmcLine({.ew = "X"})).empty());
  EXPECT_TRUE(parse(rmcLine({.lat = ""})).empty());
  EXPECT_TRUE(parse(rmcLine({.lat = "51A8.60000"})).empty());
}

TEST(NmeaParser, IgnoresOtherSentences)
{
  EXPECT_TRUE(parse(test::nmea("GNGSA,A,3,01,02,03,,,,,,,,,,1.94,1.01,1.66")).empty());
  EXPECT_TRUE(parse(test::nmea("GPGSV,1,1,01,01,40,083,46")).empty());
  EXPECT_TRUE(parse(test::nmea("PUBX,00,031245.00,5128.60000,N,00000.30000,W")).empty());
}

TEST(NmeaParser, LostBytesDropTheSentence)
{
  std::string text{test::RMC};
  text.erase(20, 10);
  text += test::GGA;
  const std::vector<NmeaReading> readings{parse(text)};
  ASSERT_EQ(readings.size(), 1U);
  EXPECT_TRUE(std::holds_alternative<GgaReading_t>(readings.front()));
}

TEST(NmeaParser, RestartsAtDollar)
{
  std::string text{test::RMC.substr(0, test::RMC.size() / 2)};
  text += test::RMC;
  EXPECT_EQ(parse(text).size(), 1U);
}

TEST(NmeaParser, OverlongLineIsDropped)
{
  std::string text{"$" + std::string(200, 'A')};
  text += test::RMC;
  EXPECT_EQ(parse(text).size(), 1U);
}

} // namespace
