/// @file
/// ShaftUnwrapper turns Feedback 360 samples into a continuous multi-turn shaft angle.

#include "core/axis/shaft_unwrapper.hpp"
#include "core/hw/pulse_capture.hpp"
#include "feedback_360_sample.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <optional>

namespace
{

constexpr double TOLERANCE_DEG{0.5}; // one µs of high time is about 0.35° of shaft

constexpr core::ShaftUnwrapperConfig_t CONFIG{
    .dutyMin = test::FEEDBACK_DUTY_MIN,
    .dutyMax = test::FEEDBACK_DUTY_MAX,
    .periodMinUs = 1000,
    .periodMaxUs = 1200,
    .staleTimeoutUs = 20'000,
    .maxShaftSpeedDps = 900.0, // 180° / 900 °/s: gaps of 200 ms or more are ambiguous
};

} // namespace

TEST(ShaftUnwrapper, NoSampleIsNotOk)
{
  core::ShaftUnwrapper unwrapper{CONFIG};

  const core::ShaftAngle_t out{unwrapper.update(1'000, std::nullopt)};

  EXPECT_FALSE(out.feedbackOk);
}

TEST(ShaftUnwrapper, FirstSampleIsZero)
{
  core::ShaftUnwrapper unwrapper{CONFIG};

  const core::ShaftAngle_t out{unwrapper.update(1'000, test::feedback360Sample(123.0, 1'000))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_DOUBLE_EQ(out.angleDeg, 0.0);
  EXPECT_EQ(out.epoch, 0U);
}

TEST(ShaftUnwrapper, TracksAngleWithinATurn)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));

  const core::ShaftAngle_t out{unwrapper.update(11'000, test::feedback360Sample(130.0, 11'000))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, 30.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, ShortGapWithLargeChangeWrapsForward)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(350.0, 1'000));

  const core::ShaftAngle_t out{unwrapper.update(11'000, test::feedback360Sample(10.0, 11'000))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, 20.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, ShortGapWithLargeChangeWrapsBackward)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(10.0, 1'000));

  const core::ShaftAngle_t out{unwrapper.update(11'000, test::feedback360Sample(350.0, 11'000))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, -20.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, CountsMultipleTurns)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  uint64_t nowUs{1'000};
  (void)unwrapper.update(nowUs, test::feedback360Sample(0.0, nowUs));

  core::ShaftAngle_t out{};
  for (int step{1}; step <= 10; ++step)
  {
    nowUs += 10'000;
    out = unwrapper.update(nowUs, test::feedback360Sample(std::fmod(step * 90.0, 360.0), nowUs));
  }

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, 900.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, RepeatedSampleKeepsAngleAndIsOk)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));
  (void)unwrapper.update(11'000, test::feedback360Sample(130.0, 11'000));

  const core::ShaftAngle_t out{unwrapper.update(15'000, test::feedback360Sample(130.0, 11'000))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, 30.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, StaleSampleIsNotOkAndKeepsAngle)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));
  (void)unwrapper.update(11'000, test::feedback360Sample(130.0, 11'000));

  const core::ShaftAngle_t out{unwrapper.update(31'001, test::feedback360Sample(130.0, 11'000))};

  EXPECT_FALSE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, 30.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, PeriodOutOfRangeIsNotOk)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));

  core::PulseSample_t sample{test::feedback360Sample(130.0, 11'000)};
  sample.periodUs = CONFIG.periodMaxUs + 1;
  const core::ShaftAngle_t out{unwrapper.update(11'000, sample)};

  EXPECT_FALSE(out.feedbackOk);
  EXPECT_DOUBLE_EQ(out.angleDeg, 0.0);
}

TEST(ShaftUnwrapper, NoHighTimeIsNotOk)
{
  core::ShaftUnwrapper unwrapper{CONFIG};

  const core::ShaftAngle_t out{unwrapper.update(
      1'000,
      core::PulseSample_t{.highUs = 0, .periodUs = test::FEEDBACK_PERIOD_US, .atUs = 1'000})};

  EXPECT_FALSE(out.feedbackOk);
}

TEST(ShaftUnwrapper, HighForTheWholePeriodIsNotOk)
{
  core::ShaftUnwrapper unwrapper{CONFIG};

  const core::ShaftAngle_t out{
      unwrapper.update(1'000, core::PulseSample_t{.highUs = test::FEEDBACK_PERIOD_US,
                                                  .periodUs = test::FEEDBACK_PERIOD_US,
                                                  .atUs = 1'000})};

  EXPECT_FALSE(out.feedbackOk);
}

TEST(ShaftUnwrapper, DutyJustAboveCalibrationClampsToTurnStart)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(10.0, 1'000));

  // 0.975 is above dutyMax (0.971): read as shaft angle 0°.
  const core::ShaftAngle_t out{unwrapper.update(
      11'000,
      core::PulseSample_t{.highUs = 1'072, .periodUs = test::FEEDBACK_PERIOD_US, .atUs = 11'000})};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, -10.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, DutyJustBelowCalibrationClampsToTurnEnd)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(350.0, 1'000));

  // 0.025 is below dutyMin (0.029): read as the end of the turn, 360° ≡ 0°.
  const core::ShaftAngle_t out{unwrapper.update(
      11'000,
      core::PulseSample_t{.highUs = 28, .periodUs = test::FEEDBACK_PERIOD_US, .atUs = 11'000})};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, 10.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, LongGapWithSameShaftAngleIsAmbiguous)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));

  // 200 ms × 900 °/s = 180°: the shaft could have turned a whole turn unseen.
  const core::ShaftAngle_t out{unwrapper.update(201'000, test::feedback360Sample(100.0, 201'000))};

  EXPECT_FALSE(out.feedbackOk);
  EXPECT_EQ(out.epoch, 1U);
  EXPECT_NEAR(out.angleDeg, 0.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, GapJustBelowAmbiguityIsANormalUpdate)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));

  const core::ShaftAngle_t out{unwrapper.update(200'999, test::feedback360Sample(250.0, 200'999))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_EQ(out.epoch, 0U);
  EXPECT_NEAR(out.angleDeg, 150.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, AfterAmbiguousGapResumesFromNewestShaftAngle)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));
  (void)unwrapper.update(301'000, test::feedback360Sample(160.0, 301'000));

  const core::ShaftAngle_t out{unwrapper.update(311'000, test::feedback360Sample(170.0, 311'000))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_EQ(out.epoch, 1U);
  EXPECT_NEAR(out.angleDeg, 70.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, FeedbackReturningAfterADropoutIsAmbiguous)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));

  // No new samples for 300 ms: each tick sees the old one go stale.
  for (uint64_t nowUs{31'000}; nowUs < 301'000; nowUs += 10'000)
  {
    (void)unwrapper.update(nowUs, test::feedback360Sample(100.0, 1'000));
  }
  const core::ShaftAngle_t out{unwrapper.update(301'000, test::feedback360Sample(100.0, 301'000))};

  EXPECT_FALSE(out.feedbackOk);
  EXPECT_EQ(out.epoch, 1U);
}

TEST(ShaftUnwrapper, OlderSampleThanTheLastIsIgnored)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));
  (void)unwrapper.update(11'000, test::feedback360Sample(130.0, 11'000));

  const core::ShaftAngle_t out{unwrapper.update(12'000, test::feedback360Sample(50.0, 6'000))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, 30.0, TOLERANCE_DEG);
}

TEST(ShaftUnwrapper, SampleTimedJustAfterNowIsFresh)
{
  core::ShaftUnwrapper unwrapper{CONFIG};
  (void)unwrapper.update(1'000, test::feedback360Sample(100.0, 1'000));

  // The capture ISR can time an edge between the caller reading the clock and this call.
  const core::ShaftAngle_t out{unwrapper.update(11'000, test::feedback360Sample(130.0, 11'050))};

  EXPECT_TRUE(out.feedbackOk);
  EXPECT_NEAR(out.angleDeg, 30.0, TOLERANCE_DEG);
}
