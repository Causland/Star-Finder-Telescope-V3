/// @file
/// Host build smoke test: core headers compile and link into a GoogleTest binary.

#include "core/core.hpp"

#include <gtest/gtest.h>

TEST(CoreBuild, CompilesAsCxx26)
{
  EXPECT_GT(__cplusplus, 202302L);
}
