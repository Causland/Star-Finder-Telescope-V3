/// @file
/// GPS component: pairing RMC with GGA, fix age and staleness, and bounded reads.

#include "core/gps/gps.hpp"
#include "fakes/fake_byte_stream.hpp"
#include "nmea_sample.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <format>
#include <optional>
#include <random>
#include <string>
#include <string_view>

namespace
{

using core::Gps;
using core::GpsFix_t;

/// One second, in µs.
constexpr uint64_t SEC{1'000'000};

/// The stale timeout the tests use.
constexpr core::GpsConfig_t CONFIG{.staleTimeoutUs = 5 * SEC};

/// UTC of `test::RMC` and `test::GGA`, as Unix time in ms.
constexpr int64_t SAMPLE_UTC_MS{1'797'304'365'000};

/// An RMC and GGA pair at the position of `test::RMC`.
///
/// @param[in] time the UTC time of day, `hhmmss`.
///
/// @return the two lines.
std::string pairAt(std::string_view time)
{
  return test::nmea(
             std::format("GNRMC,{}.00,A,5128.60000,N,00000.30000,W,0.012,,151226,,,A", time)) +
         test::nmea(
             std::format("GNGGA,{}.00,5128.60000,N,00000.30000,W,1,08,1.01,46.9,M,45.4,M,,", time));
}

/// A GPS with its scripted receiver.
class GpsTest : public ::testing::Test
{
protected:
  /// Expect the fix of `test::RMC` and `test::GGA`.
  ///
  /// @param[in] ageUs the expected age, in µs.
  void expectSampleFix(uint64_t ageUs) const
  {
    const std::optional<GpsFix_t>& fix{m_gps.fix()};
    ASSERT_TRUE(fix);
    EXPECT_NEAR(fix->latDeg, 51.4766667, 1e-7);
    EXPECT_NEAR(fix->lonDeg, -0.005, 1e-7);
    EXPECT_NEAR(fix->altM, 46.9, 1e-9);
    EXPECT_EQ(fix->utcUnixMs, SAMPLE_UTC_MS);
    EXPECT_EQ(fix->ageUs, ageUs);
  }

  test::FakeByteStream m_stream; ///< The receiver's bytes.
  Gps m_gps{CONFIG, m_stream};   ///< The component under test.
};

TEST_F(GpsTest, NoFixAtFirst)
{
  EXPECT_FALSE(m_gps.fix());
  m_gps.step(SEC);
  EXPECT_FALSE(m_gps.fix());
}

TEST_F(GpsTest, PairGivesAFix)
{
  m_stream.push(test::RMC);
  m_stream.push(test::GGA);
  m_gps.step(SEC);
  expectSampleFix(0);
}

TEST_F(GpsTest, OrderDoesNotMatter)
{
  m_stream.push(test::GGA);
  m_stream.push(test::RMC);
  m_gps.step(SEC);
  expectSampleFix(0);
}

TEST_F(GpsTest, OneSentenceIsNotEnough)
{
  m_stream.push(test::RMC);
  m_gps.step(SEC);
  EXPECT_FALSE(m_gps.fix());

  test::FakeByteStream ggaOnly;
  Gps other{CONFIG, ggaOnly};
  ggaOnly.push(test::GGA);
  other.step(SEC);
  EXPECT_FALSE(other.fix());
}

TEST_F(GpsTest, DifferentSecondsDoNotPair)
{
  m_stream.push(test::RMC);
  m_stream.push(test::nmea("GNGGA,031246.00,5128.60000,N,00000.30000,W,1,08,1.01,46.9,M,45.4,M,,"));
  m_gps.step(SEC);
  EXPECT_FALSE(m_gps.fix());
}

TEST_F(GpsTest, SplitReadsGiveTheSameFix)
{
  for (const std::size_t chunk : {1U, 7U, 64U})
  {
    SCOPED_TRACE(chunk);
    test::FakeByteStream stream;
    stream.setChunk(chunk);
    stream.push(test::RMC);
    stream.push(test::GGA);
    Gps gps{CONFIG, stream};
    while (stream.pending() > 0)
    {
      gps.step(SEC);
    }
    const std::optional<GpsFix_t>& fix{gps.fix()};
    ASSERT_TRUE(fix);
    EXPECT_NEAR(fix->latDeg, 51.4766667, 1e-7);
    EXPECT_NEAR(fix->lonDeg, -0.005, 1e-7);
    EXPECT_NEAR(fix->altM, 46.9, 1e-9);
    EXPECT_EQ(fix->utcUnixMs, SAMPLE_UTC_MS);
  }
}

TEST_F(GpsTest, AgeGrowsThenFixGoesStale)
{
  m_stream.push(pairAt("031245"));
  m_gps.step(SEC);
  m_gps.step(6 * SEC);
  expectSampleFix(5 * SEC);
  m_gps.step((6 * SEC) + 1);
  EXPECT_FALSE(m_gps.fix());
}

TEST_F(GpsTest, DropoutKeepsTheFixUntilStale)
{
  m_stream.push(pairAt("031245"));
  m_gps.step(SEC);
  for (uint64_t sec{2}; sec <= 6; ++sec)
  {
    m_stream.push("$GNRMC,031244.00,V,,,,,,,151226,,,N*60\r\n");
    m_stream.push("$GNGGA,031244.00,,,,,0,00,99.99,,,,,,*78\r\n");
    m_gps.step(sec * SEC);
    expectSampleFix((sec - 1) * SEC);
  }
  m_gps.step((6 * SEC) + 1);
  EXPECT_FALSE(m_gps.fix());
}

TEST_F(GpsTest, FixReturnsAfterADropout)
{
  m_stream.push(pairAt("031245"));
  m_gps.step(SEC);
  m_gps.step(60 * SEC);
  ASSERT_FALSE(m_gps.fix());

  m_stream.push(pairAt("031345"));
  m_gps.step(61 * SEC);
  ASSERT_TRUE(m_gps.fix());
  EXPECT_EQ(m_gps.fix()->ageUs, 0U);
  EXPECT_EQ(m_gps.fix()->utcUnixMs, SAMPLE_UTC_MS + 60'000);
}

TEST_F(GpsTest, RepeatedSecondDoesNotRefresh)
{
  for (uint64_t sec{1}; sec <= 6; ++sec)
  {
    m_stream.push(pairAt("031245"));
    m_gps.step(sec * SEC);
    EXPECT_TRUE(m_gps.fix());
  }
  m_stream.push(pairAt("031245"));
  m_gps.step(7 * SEC);
  EXPECT_FALSE(m_gps.fix());
}

TEST_F(GpsTest, BadChecksumKeepsTheLastFix)
{
  m_stream.push(pairAt("031245"));
  m_gps.step(SEC);
  std::string next{pairAt("031246")};
  for (std::size_t star{next.find('*')}; star != std::string::npos; star = next.find('*', star + 1))
  {
    next[star + 1] = next[star + 1] == '0' ? '1' : '0';
  }
  m_stream.push(next);
  m_gps.step(2 * SEC);
  expectSampleFix(SEC);
}

TEST_F(GpsTest, NoiseNeverGivesAFix)
{
  // A fixed seed keeps the test repeatable.
  std::minstd_rand random{1}; // NOLINT(cert-msc32-c,cert-msc51-cpp,bugprone-random-generator-seed)
  std::string noise;
  for (int i{}; i < 10'000; ++i)
  {
    noise.push_back(static_cast<char>(random() & 0xFFU));
  }
  m_stream.push(noise);
  while (m_stream.pending() > 0)
  {
    m_gps.step(SEC);
    EXPECT_FALSE(m_gps.fix());
  }
}

TEST_F(GpsTest, StepIsBounded)
{
  m_stream.push(std::string(1000, 'x'));
  m_gps.step(SEC);
  EXPECT_EQ(m_stream.pending(), 1000U - core::MAX_GPS_BYTES_PER_STEP);
  EXPECT_EQ(m_stream.pending(), 744U);
}

} // namespace
