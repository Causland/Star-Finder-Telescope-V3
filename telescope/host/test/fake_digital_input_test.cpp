/// @file
/// FakeDigitalInput reports the state the test set, as the supervisor tests rely on.

#include "core/hw/digital_input.hpp"
#include "fakes/fake_digital_input.hpp"

#include <gtest/gtest.h>

TEST(FakeDigitalInput, StartsInactive)
{
  test::FakeDigitalInput fake{};
  core::DigitalInput& input{fake};

  EXPECT_FALSE(input.active());
}

TEST(FakeDigitalInput, ReportsTheSetStateOnEveryCall)
{
  test::FakeDigitalInput fake{};
  core::DigitalInput& input{fake};

  fake.setActive(true);

  EXPECT_TRUE(input.active());
  EXPECT_TRUE(input.active());
}
