/// @file
/// Tests for sim::GpsModel, read through the firmware's core::Gps.

#include "core/gps/gps.hpp"
#include "core/hw/byte_stream.hpp"
#include "sim/gps_stream.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace
{

/// The firmware's GPS default.
constexpr core::GpsConfig_t GPS_CONFIG{.staleTimeoutUs = 5'000'000};

/// Time between `core::Gps` steps, in µs.
constexpr uint64_t STEP_US{10'000};

/// One second, in µs.
constexpr uint64_t SECOND_US{1'000'000};

/// UTC at telescope time 0: 2026-12-15 03:12:44.300, so UTC seconds start at telescope
/// times 0.7 s, 1.7 s, ...
const int64_t UTC_AT_ZERO_MS{
    []
    {
      using namespace std::chrono;
      const sys_time<milliseconds> utc{sys_days{2026y / 12 / 15} + 3h + 12min + 44s + 300ms};
      return utc.time_since_epoch().count();
    }()};

/// A receiver in the southern and western hemispheres, below sea level.
constexpr sim::GpsParams_t PARAMS{.latDeg = -33.8568,
                                  .lonDeg = -70.6483,
                                  .altM = -12.5,
                                  .timeToFixUs = 5'000'000,
                                  .neverFix = false,
                                  .baud = 9600,
                                  .rxBufferBytes = 1024};

/// The model as a byte stream, read at a time the test sets.
class ModelStream final : public core::ByteStream
{
public:
  /// @param[in] model the receiver; must outlive the stream.
  explicit ModelStream(sim::GpsModel& model) : m_model{model} {}

  std::size_t read(std::span<std::byte> out) override { return m_model.read(m_nowUs, out); }

  /// @param[in] nowUs the time the next reads are at, in µs.
  void setNowUs(uint64_t nowUs) { m_nowUs = nowUs; }

private:
  sim::GpsModel& m_model; ///< The receiver.
  uint64_t m_nowUs{};     ///< The time reads are at, in µs.
};

/// A receiver read by the firmware's GPS component, stepped every `STEP_US`.
class GpsHarness
{
public:
  /// @param[in] params the receiver.
  explicit GpsHarness(const sim::GpsParams_t& params)
      : m_model{params, UTC_AT_ZERO_MS}, m_stream{m_model}, m_gps{GPS_CONFIG, m_stream}
  {
  }

  /// Step the GPS every `STEP_US` up to a time.
  ///
  /// @param[in] untilUs the last step's time, in µs.
  void runUntil(uint64_t untilUs)
  {
    for (; m_nowUs <= untilUs; m_nowUs += STEP_US)
    {
      m_stream.setNowUs(m_nowUs);
      m_gps.step(m_nowUs);
    }
  }

  /// @return the GPS's fix after the last step.
  [[nodiscard]] const std::optional<core::GpsFix_t>& fix() const { return m_gps.fix(); }

  /// @return the receiver.
  [[nodiscard]] sim::GpsModel& model() { return m_model; }

private:
  sim::GpsModel m_model; ///< The receiver.
  ModelStream m_stream;  ///< Its bytes.
  core::Gps m_gps;       ///< The firmware's GPS.
  uint64_t m_nowUs{};    ///< The next step's time, in µs.
};

TEST(SimGps, NoFixBeforeTheTimeToFix)
{
  GpsHarness harness{PARAMS};

  harness.runUntil(5 * SECOND_US);

  EXPECT_EQ(harness.fix(), std::nullopt);
}

TEST(SimGps, FixesAfterTheTimeToFix)
{
  GpsHarness harness{PARAMS};

  // The first fixed second starts at 5.7 s; its sentences take about 0.15 s.
  harness.runUntil(6 * SECOND_US);

  const std::optional<core::GpsFix_t>& fix{harness.fix()};
  if (!fix)
  {
    FAIL() << "no fix";
  }
  EXPECT_NEAR(fix->latDeg, PARAMS.latDeg, 1e-6);
  EXPECT_NEAR(fix->lonDeg, PARAMS.lonDeg, 1e-6);
  EXPECT_NEAR(fix->altM, PARAMS.altM, 0.05);
  EXPECT_EQ(fix->utcUnixMs, UTC_AT_ZERO_MS + 5'700);
}

TEST(SimGps, FixUtcFollowsTheClock)
{
  GpsHarness harness{PARAMS};

  harness.runUntil(30 * SECOND_US);

  const std::optional<core::GpsFix_t>& fix{harness.fix()};
  if (!fix)
  {
    FAIL() << "no fix";
  }
  EXPECT_EQ(fix->utcUnixMs, UTC_AT_ZERO_MS + 29'700);
  EXPECT_LT(fix->ageUs, SECOND_US);
}

TEST(SimGps, NeverFixStaysWithoutAFix)
{
  sim::GpsParams_t params{PARAMS};
  params.neverFix = true;
  GpsHarness harness{params};

  harness.runUntil(30 * SECOND_US);

  EXPECT_EQ(harness.fix(), std::nullopt);
}

TEST(SimGps, FixEnabledAtRunTimeFixesANeverFixReceiver)
{
  sim::GpsParams_t params{PARAMS};
  params.neverFix = true;
  GpsHarness harness{params};
  harness.runUntil(10 * SECOND_US);
  ASSERT_EQ(harness.fix(), std::nullopt);

  harness.model().setFixEnabled(true);
  harness.runUntil(12 * SECOND_US);

  EXPECT_NE(harness.fix(), std::nullopt);
}

TEST(SimGps, FixDisabledAtRunTimeLosesTheFix)
{
  GpsHarness harness{PARAMS};
  harness.runUntil(10 * SECOND_US);
  ASSERT_NE(harness.fix(), std::nullopt);

  harness.model().setFixEnabled(false);
  // The last fix goes stale after the firmware's 5 s timeout at the latest.
  harness.runUntil(17 * SECOND_US);

  EXPECT_EQ(harness.fix(), std::nullopt);
}

TEST(GpsModel, FixedAtFollowsTheTimeToFixAndTheFixSwitch)
{
  sim::GpsModel model{PARAMS, UTC_AT_ZERO_MS};

  EXPECT_FALSE(model.fixedAt(PARAMS.timeToFixUs - 1));
  EXPECT_TRUE(model.fixedAt(PARAMS.timeToFixUs));
  model.setFixEnabled(false);
  EXPECT_FALSE(model.fixedAt(PARAMS.timeToFixUs));
  model.setFixEnabled(true);
  EXPECT_TRUE(model.fixedAt(PARAMS.timeToFixUs));
}

TEST(GpsModel, SendsSentencesBeforeTheFix)
{
  sim::GpsModel model{PARAMS, UTC_AT_ZERO_MS};
  std::array<std::byte, 1024> buffer{};

  EXPECT_GT(model.read(2 * SECOND_US, buffer), 0U);
}

TEST(GpsModel, BytesArriveAtTheLineRate)
{
  sim::GpsModel model{PARAMS, UTC_AT_ZERO_MS};
  std::array<std::byte, 1024> buffer{};

  // Nothing before the first second starts at 0.7 s.
  EXPECT_EQ(model.read(699'999, buffer), 0U);
  // 9600 baud, 8N1: 960 bytes/s, so 9.6 bytes in 10 ms.
  EXPECT_EQ(model.read(710'000, buffer), 9U);
  EXPECT_EQ(model.read(710'000, buffer), 0U);
  EXPECT_EQ(model.read(720'000, buffer), 10U);
}

TEST(GpsModel, ReadTakesNoMoreThanTheBuffer)
{
  sim::GpsModel model{PARAMS, UTC_AT_ZERO_MS};
  std::array<std::byte, 4> buffer{};

  EXPECT_EQ(model.read(2 * SECOND_US, buffer), buffer.size());
}

TEST(GpsModel, FullReceiveBufferDropsBytes)
{
  sim::GpsParams_t params{PARAMS};
  params.rxBufferBytes = 100;
  sim::GpsModel model{params, UTC_AT_ZERO_MS};
  std::array<std::byte, 1024> buffer{};

  EXPECT_EQ(model.read(10 * SECOND_US, buffer), 100U);
}

TEST(GpsModel, NoFixSentencesHaveTheTimeButNoPosition)
{
  const sim::GpsModel model{PARAMS, UTC_AT_ZERO_MS};

  // 2026-12-15 03:12:45 UTC. Checksums checked outside this project.
  EXPECT_EQ(model.sentences((UTC_AT_ZERO_MS / 1000) + 1, false),
            "$GNGGA,031245.00,,,,,0,00,99.99,,,,,,*79\r\n"
            "$GNRMC,031245.00,V,,,,,,,151226,,,N*61\r\n");
}

TEST(GpsModel, FixSentencesCarryThePosition)
{
  const sim::GpsModel model{PARAMS, UTC_AT_ZERO_MS};

  EXPECT_EQ(model.sentences((UTC_AT_ZERO_MS / 1000) + 1, true),
            "$GNGGA,031245.00,3351.40800,S,07038.89800,W,1,08,1.00,-12.5,M,0.0,M,,*63\r\n"
            "$GNRMC,031245.00,A,3351.40800,S,07038.89800,W,0.000,,151226,,,A*6E\r\n");
}

} // namespace
