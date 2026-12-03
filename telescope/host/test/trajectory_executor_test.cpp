/// @file
/// TrajectoryExecutor validates and splices appends and interpolates the setpoint.

#include "core/reject_reason.hpp"
#include "core/trajectory/trajectory_executor.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <vector>

using core::RejectReason;
using core::TrajectoryPoint_t;

namespace
{

constexpr uint32_t ID{7};
/// Time of the uploads in most tests, before every point.
constexpr uint64_t UPLOAD_US{50};
/// Points per wire batch.
constexpr std::size_t BATCH{32};

/// A trajectory point.
///
/// @param[in] tUs the point's time, in µs.
/// @param[in] azDeg the azimuth angle, in degrees.
/// @param[in] elDeg the elevation angle, in degrees.
///
/// @return the point.
TrajectoryPoint_t pt(uint64_t tUs, double azDeg, double elDeg = 0.0)
{
  return {.tUs = tUs, .azDeg = azDeg, .elDeg = elDeg};
}

/// `count` points 10 µs apart from `firstUs`, az equal to the time.
///
/// @param[in] firstUs the first point's time, in µs.
/// @param[in] count the number of points.
///
/// @return the points.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; units are in the names.
std::vector<TrajectoryPoint_t> run(uint64_t firstUs, std::size_t count)
{
  std::vector<TrajectoryPoint_t> points;
  for (std::size_t k{}; k < count; ++k)
  {
    const uint64_t tUs{firstUs + (10 * k)};
    points.push_back(pt(tUs, static_cast<double>(tUs)));
  }
  return points;
}

/// The refusal reason of a result, or none when it was accepted.
///
/// @param[in] result an append result.
///
/// @return the reason, or none.
std::optional<RejectReason> rejected(const core::RequestResult& result)
{
  return result ? std::nullopt : std::optional<RejectReason>{result.error()};
}

/// An executor and helpers that read its optionals safely.
class TrajectoryExecutorTest : public ::testing::Test
{
protected:
  /// Append a batch.
  ///
  /// @param[in] nowUs the current time, in µs.
  /// @param[in] id the trajectory id.
  /// @param[in] points the batch.
  ///
  /// @return the executor's result.
  // NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; units are in the names.
  core::RequestResult append(uint64_t nowUs, uint32_t id,
                             std::initializer_list<TrajectoryPoint_t> points)
  {
    const std::vector<TrajectoryPoint_t> batch{points};
    return m_executor.append(nowUs, id, batch);
  }

  /// Fill the buffer with 256 points `t = 100 + 10·k` in 8 batches of 32, at `UPLOAD_US`.
  void fill()
  {
    for (std::size_t b{}; b < core::TRAJECTORY_CAPACITY / BATCH; ++b)
    {
      const std::vector<TrajectoryPoint_t> batch{run(100 + (10 * BATCH * b), BATCH)};
      ASSERT_TRUE(m_executor.append(UPLOAD_US, ID, batch).has_value());
    }
  }

  /// The setpoint's azimuth, or NaN (failing any comparison) when there is none.
  ///
  /// @param[in] nowUs the current time, in µs.
  ///
  /// @return the azimuth, in degrees.
  double az(uint64_t nowUs)
  {
    const std::optional<core::AzEl_t> sp{m_executor.setpoint(nowUs)};
    return sp ? sp->azDeg : NAN;
  }

  /// The setpoint's elevation, or NaN when there is none.
  ///
  /// @param[in] nowUs the current time, in µs.
  ///
  /// @return the elevation, in degrees.
  double el(uint64_t nowUs)
  {
    const std::optional<core::AzEl_t> sp{m_executor.setpoint(nowUs)};
    return sp ? sp->elDeg : NAN;
  }

  /// The number of buffered points.
  ///
  /// @return the count.
  [[nodiscard]] uint32_t buffered() const { return m_executor.snapshot(0).buffered; }

  core::TrajectoryExecutor m_executor; ///< The executor under test.
};

// --- Append validation ---

TEST_F(TrajectoryExecutorTest, PlainAppendIntoAnEmptyBufferIsAccepted)
{
  EXPECT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_FALSE(m_executor.empty());
  EXPECT_EQ(m_executor.lastPointUs(), 110U);
  EXPECT_EQ(m_executor.snapshot(UPLOAD_US).id, ID);
  EXPECT_EQ(buffered(), 2U);
}

TEST_F(TrajectoryExecutorTest, PlainAppendExtendsTheBuffer)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_TRUE(append(UPLOAD_US, ID, {pt(120, 20)}).has_value());
  EXPECT_EQ(buffered(), 3U);
  EXPECT_EQ(m_executor.lastPointUs(), 120U);
}

TEST_F(TrajectoryExecutorTest, PointAtNowIsInThePast)
{
  EXPECT_EQ(rejected(append(100, ID, {pt(100, 0)})), RejectReason::POINT_IN_PAST);
  EXPECT_TRUE(m_executor.empty());
}

TEST_F(TrajectoryExecutorTest, WholeBatchIsRejectedWhenOnlyTheLastPointIsBad)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_EQ(rejected(append(UPLOAD_US, ID, {pt(120, 0), pt(130, 0), pt(125, 0)})),
            RejectReason::OUT_OF_ORDER);
  EXPECT_EQ(buffered(), 2U);
  EXPECT_EQ(m_executor.lastPointUs(), 110U);
}

TEST_F(TrajectoryExecutorTest, EqualTimesAreOutOfOrder)
{
  EXPECT_EQ(rejected(append(UPLOAD_US, ID, {pt(120, 0), pt(120, 0)})), RejectReason::OUT_OF_ORDER);
}

TEST_F(TrajectoryExecutorTest, DifferentIdIsRejectedWhileNotEmpty)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_EQ(rejected(append(UPLOAD_US, 8, {pt(120, 0)})), RejectReason::ID_MISMATCH);
  EXPECT_EQ(m_executor.snapshot(UPLOAD_US).id, ID);
}

TEST_F(TrajectoryExecutorTest, PastPointIsReportedBeforeIdMismatch)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_EQ(rejected(append(150, 8, {pt(140, 0)})), RejectReason::POINT_IN_PAST);
}

TEST_F(TrajectoryExecutorTest, OverfillingTheBufferIsRejected)
{
  fill();
  // 8 batches of 32: points 100 … 2650.
  EXPECT_EQ(rejected(append(UPLOAD_US, ID, {pt(2660, 0)})), RejectReason::BUFFER_FULL);
  EXPECT_EQ(buffered(), core::TRAJECTORY_CAPACITY);
}

TEST_F(TrajectoryExecutorTest, EmptyBatchChangesNothing)
{
  EXPECT_TRUE(append(UPLOAD_US, ID, {}).has_value());
  EXPECT_TRUE(m_executor.empty());
  EXPECT_EQ(m_executor.snapshot(UPLOAD_US).id, 0U);
}

// --- Setpoint, end, time to end ---

TEST_F(TrajectoryExecutorTest, EmptyBufferHasNoSetpoint)
{
  EXPECT_FALSE(m_executor.setpoint(0));
  EXPECT_FALSE(m_executor.endReached(0));
  EXPECT_EQ(m_executor.snapshot(0).timeToEndUs, 0);
}

TEST_F(TrajectoryExecutorTest, BeforeTheFirstPointGivesTheFirstPoint)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 5, 6), pt(110, 10, 10)}).has_value());
  EXPECT_DOUBLE_EQ(az(60), 5.0);
  EXPECT_DOUBLE_EQ(el(60), 6.0);
  EXPECT_FALSE(m_executor.endReached(60));
}

TEST_F(TrajectoryExecutorTest, BetweenPointsInterpolatesLinearly)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0, 20), pt(110, 10, 10)}).has_value());
  // 4/10 of the way: az 0 + 0.4·10, el 20 − 0.4·10.
  EXPECT_DOUBLE_EQ(az(104), 4.0);
  EXPECT_DOUBLE_EQ(el(104), 16.0);
}

TEST_F(TrajectoryExecutorTest, AtAPointGivesItsAngles)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10), pt(120, 30)}).has_value());
  EXPECT_DOUBLE_EQ(az(110), 10.0);
}

TEST_F(TrajectoryExecutorTest, AfterTheLastPointHoldsItAndReachesTheEnd)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0, 20), pt(110, 10, 10)}).has_value());
  EXPECT_FALSE(m_executor.endReached(109));
  EXPECT_TRUE(m_executor.endReached(110));
  EXPECT_TRUE(m_executor.endReached(120));
  EXPECT_DOUBLE_EQ(az(120), 10.0);
  EXPECT_DOUBLE_EQ(el(120), 10.0);
}

TEST_F(TrajectoryExecutorTest, SinglePointGoTo)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(200, 30, 40)}).has_value());
  EXPECT_DOUBLE_EQ(az(150), 30.0);
  EXPECT_DOUBLE_EQ(el(150), 40.0);
  EXPECT_FALSE(m_executor.endReached(150));
  EXPECT_TRUE(m_executor.endReached(200));
}

TEST_F(TrajectoryExecutorTest, TimeToEndCountsDownAndGoesNegative)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_EQ(m_executor.snapshot(104).timeToEndUs, 6);
  EXPECT_EQ(m_executor.snapshot(115).timeToEndUs, -5);
}

TEST_F(TrajectoryExecutorTest, InterpolatesWithLargeTimes)
{
  // Beyond 2^53 µs a `double` no longer holds every integer, so a fraction from absolute
  // times would round T + 1 to T; the integer differences stay exact.
  constexpr uint64_t T_US{uint64_t{1} << 60};
  ASSERT_TRUE(append(T_US - 1, ID, {pt(T_US, 0), pt(T_US + 1'000'000, 10)}).has_value());
  // 1 µs of a 1 s segment: 10° · 1e-6.
  EXPECT_DOUBLE_EQ(az(T_US + 1), 1e-5);
}

TEST_F(TrajectoryExecutorTest, AzimuthIsNotWrapped)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 350), pt(110, 370)}).has_value());
  EXPECT_DOUBLE_EQ(az(105), 360.0);
  EXPECT_DOUBLE_EQ(az(108), 366.0);
}

// --- Rolling window and clear ---

/// Buffer `100:0, 110:10, 120:20, 130:30`, id 7, uploaded at 50.
class TrajectoryExecutorRollingTest : public TrajectoryExecutorTest
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(
        append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10), pt(120, 20), pt(130, 30)}).has_value());
  }
};

TEST_F(TrajectoryExecutorRollingTest, SeveralPastSegmentsDropInOneCall)
{
  EXPECT_DOUBLE_EQ(az(125), 25.0);
  EXPECT_EQ(buffered(), 2U);
  EXPECT_EQ(m_executor.snapshot(125).index, 2U);
}

TEST_F(TrajectoryExecutorRollingTest, PointsAtNowAreNotDroppedEarly)
{
  EXPECT_DOUBLE_EQ(az(110), 10.0);
  // 110 is the front.
  EXPECT_EQ(buffered(), 3U);
  EXPECT_EQ(m_executor.snapshot(110).index, 1U);
}

TEST_F(TrajectoryExecutorRollingTest, AfterTheEndOnlyTheLastPointRemains)
{
  EXPECT_DOUBLE_EQ(az(500), 30.0);
  EXPECT_EQ(buffered(), 1U);
  EXPECT_EQ(m_executor.snapshot(500).index, 3U);
  EXPECT_TRUE(m_executor.endReached(500));
}

TEST_F(TrajectoryExecutorRollingTest, ClearEmptiesTheBufferAndResetsTheId)
{
  m_executor.clear();
  EXPECT_TRUE(m_executor.empty());
  const core::TrajectorySnapshot_t snap{m_executor.snapshot(UPLOAD_US)};
  EXPECT_EQ(snap.id, 0U);
  EXPECT_EQ(snap.buffered, 0U);
  EXPECT_EQ(snap.index, 0U);
  EXPECT_EQ(snap.timeToEndUs, 0);
  EXPECT_TRUE(append(UPLOAD_US, 9, {pt(200, 0)}).has_value());
  EXPECT_EQ(m_executor.snapshot(UPLOAD_US).id, 9U);
}

TEST_F(TrajectoryExecutorRollingTest, ClearResetsPointsPassed)
{
  EXPECT_DOUBLE_EQ(az(125), 25.0);
  m_executor.clear();
  ASSERT_TRUE(append(130, 9, {pt(200, 0), pt(210, 0)}).has_value());
  EXPECT_EQ(m_executor.snapshot(130).index, 0U);
}

TEST_F(TrajectoryExecutorRollingTest, RejectedAppendStillDropsPastSegments)
{
  EXPECT_EQ(rejected(append(125, 8, {pt(140, 0)})), RejectReason::ID_MISMATCH);
  EXPECT_EQ(buffered(), 2U);
  EXPECT_EQ(m_executor.snapshot(125).index, 2U);
}

TEST_F(TrajectoryExecutorTest, AppendDropsPastSegmentsBeforeCheckingCapacity)
{
  fill();
  // At 420, points 100 … 410 (32) are past; 420 is the front.
  const std::vector<TrajectoryPoint_t> batch{run(2660, BATCH)};
  EXPECT_TRUE(m_executor.append(420, ID, batch).has_value());
  EXPECT_EQ(buffered(), core::TRAJECTORY_CAPACITY);
  EXPECT_EQ(m_executor.snapshot(420).index, 32U);
}

// --- Splice and anchor ---

TEST_F(TrajectoryExecutorTest, SpliceReplacesLaterPointsAndKeepsEarlierOnes)
{
  ASSERT_TRUE(
      append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10), pt(120, 20), pt(130, 30)}).has_value());
  EXPECT_TRUE(append(UPLOAD_US, ID, {pt(115, 99), pt(125, 0)}).has_value());
  // 100, 110 kept; 120, 130 replaced.
  EXPECT_EQ(buffered(), 4U);
  EXPECT_EQ(m_executor.lastPointUs(), 125U);
  EXPECT_DOUBLE_EQ(az(110), 10.0);
  EXPECT_DOUBLE_EQ(az(115), 99.0);
}

TEST_F(TrajectoryExecutorTest, SpliceAtAnExistingTimeReplacesThatPoint)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10), pt(120, 20)}).has_value());
  EXPECT_TRUE(append(UPLOAD_US, ID, {pt(110, 50)}).has_value());
  EXPECT_EQ(buffered(), 2U);
  EXPECT_DOUBLE_EQ(az(110), 50.0);
}

TEST_F(TrajectoryExecutorTest, SpliceAnchorKeepsTheSetpointAtNow)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_TRUE(append(104, ID, {pt(110, 20)}).has_value());
  // 100, anchor 104:4, 110:20.
  EXPECT_EQ(buffered(), 3U);
  EXPECT_DOUBLE_EQ(az(104), 4.0); // not 8 (0 → 20 at 4/10)
  // Anchor to 110: 4 + 3/6 · 16.
  EXPECT_DOUBLE_EQ(az(107), 12.0);
  EXPECT_DOUBLE_EQ(az(110), 20.0);
}

TEST_F(TrajectoryExecutorTest, AnchorAlsoHoldsElevation)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0, 10), pt(110, 10, 30)}).has_value());
  ASSERT_TRUE(append(104, ID, {pt(110, 20, 0)}).has_value());
  EXPECT_DOUBLE_EQ(az(104), 4.0);
  // 10 + 0.4 · 20.
  EXPECT_DOUBLE_EQ(el(104), 18.0);
}

TEST_F(TrajectoryExecutorTest, BatchAfterTheRunningSegmentAddsNoAnchor)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10), pt(120, 20)}).has_value());
  EXPECT_TRUE(append(104, ID, {pt(115, 99)}).has_value());
  EXPECT_EQ(buffered(), 3U);
  EXPECT_DOUBLE_EQ(az(104), 4.0);
}

TEST_F(TrajectoryExecutorTest, SpliceAtTheRunningPointNeedsNoAnchor)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10), pt(120, 20)}).has_value());
  EXPECT_TRUE(append(110, ID, {pt(120, 50)}).has_value());
  // 100 dropped, 110 kept, no anchor.
  EXPECT_EQ(buffered(), 2U);
  EXPECT_DOUBLE_EQ(az(110), 10.0);
  EXPECT_DOUBLE_EQ(az(115), 30.0);
}

TEST_F(TrajectoryExecutorTest, AppendAfterTheEndAnchorsTheHeldPoint)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_TRUE(append(115, ID, {pt(125, 30)}).has_value());
  // 110, anchor 115:10, 125.
  EXPECT_EQ(buffered(), 3U);
  EXPECT_FALSE(m_executor.endReached(115));
  EXPECT_DOUBLE_EQ(az(115), 10.0);
  EXPECT_DOUBLE_EQ(az(120), 20.0);
}

TEST_F(TrajectoryExecutorTest, SpliceBeforeTheFirstPointReplacesEverything)
{
  ASSERT_TRUE(append(UPLOAD_US, ID, {pt(100, 0), pt(110, 10)}).has_value());
  EXPECT_TRUE(append(UPLOAD_US, ID, {pt(95, 7)}).has_value());
  EXPECT_EQ(buffered(), 1U);
  EXPECT_DOUBLE_EQ(az(UPLOAD_US), 7.0);
}

TEST_F(TrajectoryExecutorTest, AnchorCountsTowardCapacity)
{
  fill();
  // At 104: 100 kept, anchor 104, then the batch.
  const std::vector<TrajectoryPoint_t> tooMany{run(110, 255)};
  EXPECT_EQ(rejected(m_executor.append(104, ID, tooMany)), RejectReason::BUFFER_FULL);
  const std::vector<TrajectoryPoint_t> fits{run(110, 254)};
  EXPECT_TRUE(m_executor.append(104, ID, fits).has_value());
  EXPECT_EQ(buffered(), core::TRAJECTORY_CAPACITY);
}

} // namespace
