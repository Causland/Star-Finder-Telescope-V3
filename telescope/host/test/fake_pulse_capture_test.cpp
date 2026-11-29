/// @file
/// FakePulseCapture returns the sample the test set, as the axis tests rely on.

#include "core/hw/pulse_capture.hpp"
#include "fakes/fake_pulse_capture.hpp"

#include <gtest/gtest.h>

#include <optional>

TEST(FakePulseCapture, ReturnsNulloptUntilASampleIsSet)
{
  test::FakePulseCapture fake{};
  core::PulseCapture& capture{fake};

  EXPECT_EQ(capture.latest(), std::nullopt);
}

TEST(FakePulseCapture, ReturnsTheSetSampleOnEveryCall)
{
  test::FakePulseCapture fake{};
  core::PulseCapture& capture{fake};
  const core::PulseSample_t sample{.highUs = 550, .periodUs = 1099, .atUs = 20'000};

  fake.setSample(sample);

  EXPECT_EQ(capture.latest(), sample);
  EXPECT_EQ(capture.latest(), sample);
}
