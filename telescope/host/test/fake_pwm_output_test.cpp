/// @file
/// FakePwmOutput records every call in order, as the axis tests rely on.

#include "core/hw/pwm_output.hpp"
#include "fakes/fake_pwm_output.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

using ::testing::ElementsAre;
using ::testing::IsEmpty;

TEST(FakePwmOutput, StartsWithNoCalls)
{
  const test::FakePwmOutput pwm{};
  EXPECT_THAT(pwm.calls(), IsEmpty());
}

TEST(FakePwmOutput, RecordsCallsInOrderThroughTheInterface)
{
  test::FakePwmOutput fake{};
  core::PwmOutput& pwm{fake};

  pwm.setPulseUs(1500);
  pwm.stop();
  pwm.setPulseUs(1580);

  EXPECT_THAT(
      fake.calls(),
      ElementsAre(test::PwmCall_t{.kind = test::PwmCall_t::Kind::SET_PULSE, .widthUs = 1500},
                  test::PwmCall_t{.kind = test::PwmCall_t::Kind::STOP},
                  test::PwmCall_t{.kind = test::PwmCall_t::Kind::SET_PULSE, .widthUs = 1580}));
}
