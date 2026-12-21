/// @file
/// Tests for sim::BoundedQueue.

#include "sim/bounded_queue.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <optional>

namespace
{

TEST(BoundedQueue, PopsInPushOrder)
{
  sim::BoundedQueue<int, 3> queue;
  ASSERT_TRUE(queue.tryPush(1));
  ASSERT_TRUE(queue.tryPush(2));

  EXPECT_EQ(queue.tryPop(), std::optional<int>{1});
  EXPECT_EQ(queue.tryPop(), std::optional<int>{2});
}

TEST(BoundedQueue, RefusesAPushWhenFull)
{
  sim::BoundedQueue<int, 2> queue;
  ASSERT_TRUE(queue.tryPush(1));
  ASSERT_TRUE(queue.tryPush(2));

  EXPECT_FALSE(queue.tryPush(3));
}

TEST(BoundedQueue, KeepsOrderAcrossTheWrap)
{
  sim::BoundedQueue<int, 2> queue;
  ASSERT_TRUE(queue.tryPush(1));
  ASSERT_TRUE(queue.tryPush(2));
  ASSERT_TRUE(queue.tryPop());
  ASSERT_TRUE(queue.tryPush(3));

  EXPECT_EQ(queue.tryPop(), std::optional<int>{2});
  EXPECT_EQ(queue.tryPop(), std::optional<int>{3});
}

TEST(BoundedQueue, PopForGivesNothingWhenEmpty)
{
  sim::BoundedQueue<int, 2> queue;

  EXPECT_EQ(queue.popFor(std::chrono::milliseconds{1}), std::nullopt);
}

} // namespace
