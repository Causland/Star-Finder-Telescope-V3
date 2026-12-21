/// @file
/// Tests for sim::Mount.

#include "core/axis/shaft_unwrapper.hpp"
#include "core/axis_id.hpp"
#include "core/hw/pulse_capture.hpp"
#include "sim/mount.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <optional>

namespace
{

/// The bench servo's feedback calibration, as the firmware defaults have it.
constexpr core::ShaftUnwrapperConfig_t FEEDBACK{.dutyMin = 0.029,
                                                .dutyMax = 0.971,
                                                .periodMinUs = 950,
                                                .periodMaxUs = 1250,
                                                .staleTimeoutUs = 60'000,
                                                .maxShaftSpeedDps = 900.0};

/// One second, in µs.
constexpr uint64_t SECOND_US{1'000'000};

/// @param[in] mount the mount.
/// @param[in] nowUs the time, in µs.
/// @return the shaft angle within its turn in the az feedback, decoded as the Feedback 360
///         datasheet gives it: dutyMax is 0° and dutyMin is 360°.
std::optional<double> decodedAzDeg(sim::Mount& mount, uint64_t nowUs)
{
  const std::optional<core::PulseSample_t> sample{mount.feedback(nowUs, core::AxisId::AZ)};
  if (!sample)
  {
    return std::nullopt;
  }
  const double duty{static_cast<double>(sample->highUs) / sample->periodUs};
  return (FEEDBACK.dutyMax - duty) / (FEEDBACK.dutyMax - FEEDBACK.dutyMin) * 360.0;
}

TEST(Mount, FeedbackDecodesToTheStartingShaftAngle)
{
  sim::MountParams_t params{};
  params.axes.at(core::AZ).startShaftDeg = 90.0;
  sim::Mount mount{params};

  const std::optional<double> angleDeg{decodedAzDeg(mount, SECOND_US)};

  ASSERT_TRUE(angleDeg);
  EXPECT_NEAR(*angleDeg, 90.0, 0.5);
}

TEST(Mount, NoFeedbackBeforeTheFirstPeriodEnds)
{
  sim::Mount mount{sim::MountParams_t{}};

  EXPECT_EQ(mount.feedback(10, core::AxisId::AZ), std::nullopt);
}

TEST(Mount, APulseAboveCenterTurnsTheFirmwaresAngleUp)
{
  sim::Mount mount{sim::MountParams_t{}};
  core::ShaftUnwrapper unwrapper{FEEDBACK};
  const uint32_t centerUs{sim::ServoParams_t{}.centerUs};
  const uint64_t startUs{SECOND_US / 100};
  (void)unwrapper.update(startUs, mount.feedback(startUs, core::AxisId::AZ));

  mount.setPulseUs(startUs, core::AxisId::AZ, centerUs + 100);
  const uint64_t laterUs{startUs + (SECOND_US / 100)};
  const core::ShaftAngle_t angle{
      unwrapper.update(laterUs, mount.feedback(laterUs, core::AxisId::AZ))};

  ASSERT_TRUE(angle.feedbackOk);
  EXPECT_GT(angle.angleDeg, 0.0);
}

TEST(Mount, APulseInsideTheDeadbandDoesNotTurn)
{
  sim::Mount mount{sim::MountParams_t{}};
  const uint32_t centerUs{sim::ServoParams_t{}.centerUs};

  mount.setPulseUs(0, core::AxisId::AZ, centerUs + 10);

  EXPECT_DOUBLE_EQ(mount.truth(SECOND_US).axes.at(core::AZ).shaftDeg, 0.0);
}

TEST(Mount, GearingScalesTheAxisAngle)
{
  sim::MountParams_t params{};
  params.axes.at(core::EL).gearRatio = 4.0;
  params.axes.at(core::EL).startDeg = 30.0;
  sim::Mount mount{params};
  const sim::ServoParams_t servo{params.axes.at(core::EL).servo};

  mount.setPulseUs(0, core::AxisId::EL, servo.centerUs + servo.fullSpeedOffsetUs);
  const sim::AxisTruth_t truth{mount.truth(SECOND_US).axes.at(core::EL)};

  EXPECT_NEAR(truth.axisDeg, 30.0 + (servo.maxSpeedDps / 4.0), 1e-6);
}

} // namespace
