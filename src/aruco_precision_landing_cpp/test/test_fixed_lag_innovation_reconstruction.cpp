// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

#include <gtest/gtest.h>

#include "aruco_precision_landing_cpp/fixed_lag_innovation_reconstruction.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{

using Reason = FixedLagInnovationFallbackReason;

Eigen::Vector2d xy(double x, double y)
{
  return Eigen::Vector2d{x, y};
}

void observe(
  FixedLagInnovationReconstruction & history,
  std::uint64_t sequence,
  double receipt_time_s,
  const Eigen::Vector2d & posterior_velocity,
  TargetStateUpdateStatus status = TargetStateUpdateStatus::kUpdated,
  std::optional<double> sample_time_s = std::nullopt)
{
  history.observe(
    sequence,
    receipt_time_s,
    sample_time_s.value_or(receipt_time_s),
    status,
    posterior_velocity);
}

void initialize(
  FixedLagInnovationReconstruction & history,
  std::uint64_t sequence = 0U,
  double receipt_time_s = -0.10,
  const Eigen::Vector2d & posterior_velocity = Eigen::Vector2d::Zero())
{
  observe(
    history,
    sequence,
    receipt_time_s,
    posterior_velocity,
    TargetStateUpdateStatus::kInitialized);
}

TEST(FixedLagInnovationReconstruction, FrozenConstantsAndReasonCodesAreStable)
{
  EXPECT_DOUBLE_EQ(FixedLagInnovationReconstruction::kHistoryWindowS, 0.40);
  EXPECT_DOUBLE_EQ(FixedLagInnovationReconstruction::kRecentBoundaryS, 0.20);
  EXPECT_DOUBLE_EQ(FixedLagInnovationReconstruction::kLatestEventMaxAgeS, 0.20);
  EXPECT_DOUBLE_EQ(FixedLagInnovationReconstruction::kRecentWeight, 1.0841008128249028);
  EXPECT_DOUBLE_EQ(FixedLagInnovationReconstruction::kOldWeight, -0.24123558180605872);
  EXPECT_EQ(static_cast<int>(Reason::kNone), 0);
  EXPECT_EQ(static_cast<int>(Reason::kDisabled), 1);
  EXPECT_EQ(static_cast<int>(Reason::kNoEstimatorEvent), 2);
  EXPECT_EQ(static_cast<int>(Reason::kHistoryResetOrGap), 3);
  EXPECT_EQ(static_cast<int>(Reason::kLatestEventStale), 4);
  EXPECT_EQ(static_cast<int>(Reason::kInsufficientHistoryCoverage), 5);
  EXPECT_EQ(static_cast<int>(Reason::kNonfiniteHistory), 6);
  EXPECT_EQ(static_cast<int>(Reason::kProductionInputInvalid), 7);
  EXPECT_EQ(static_cast<int>(Reason::kTerminalPhase), 8);
  EXPECT_EQ(static_cast<int>(Reason::kNonRelativeMpcMode), 9);
  EXPECT_EQ(static_cast<int>(Reason::kShadowSolveFailed), 10);
  EXPECT_EQ(static_cast<int>(Reason::kShadowResultNonfinite), 11);
  EXPECT_EQ(static_cast<int>(Reason::kShadowCommandContractViolation), 12);
}

TEST(FixedLagInnovationReconstruction, ExactBinBoundariesMatchFrozenReplay)
{
  FixedLagInnovationReconstruction history;
  initialize(history);
  Eigen::Vector2d posterior = Eigen::Vector2d::Zero();
  const Eigen::Vector2d corrections[] = {
    xy(100.0, 1000.0),
    xy(1.0, 10.0),
    xy(2.0, 20.0),
    xy(3.0, 30.0),
    xy(4.0, 40.0)};
  for (std::size_t index = 0; index < 5; ++index) {
    posterior += corrections[index];
    observe(history, index + 1U, 0.1 * static_cast<double>(index), posterior);
  }

  const auto result = history.query(0.40, xy(0.20, -0.10));
  ASSERT_TRUE(result.valid);
  // Exact age 0.40 is open-left and excluded; exact age 0.20 belongs to recent.
  EXPECT_DOUBLE_EQ(result.old_sum_xy.x(), 1.0);
  EXPECT_DOUBLE_EQ(result.old_sum_xy.y(), 10.0);
  EXPECT_EQ(result.old_count, 1);
  EXPECT_DOUBLE_EQ(result.recent_sum_xy.x(), 2.0 + 3.0 + 4.0);
  EXPECT_DOUBLE_EQ(result.recent_sum_xy.y(), 20.0 + 30.0 + 40.0);
  EXPECT_EQ(result.recent_count, 3);
}

TEST(FixedLagInnovationReconstruction, FullCoverageAndLatestAgeAreFailClosed)
{
  FixedLagInnovationReconstruction history;
  initialize(history, 0U, 0.0);
  Eigen::Vector2d posterior = Eigen::Vector2d::Zero();
  for (std::uint64_t sequence = 1U; sequence <= 4U; ++sequence) {
    posterior += xy(0.01, 0.0);
    observe(history, sequence, 0.1 * static_cast<double>(sequence), posterior);
  }
  const auto incomplete = history.query(0.40, xy(0.2, 0.0));
  EXPECT_FALSE(incomplete.valid);
  EXPECT_EQ(incomplete.fallback_reason, Reason::kInsufficientHistoryCoverage);

  posterior += xy(0.01, 0.0);
  observe(history, 5U, 0.50, posterior);
  const auto exact_age = history.query(0.70, xy(0.2, 0.0));
  EXPECT_TRUE(exact_age.valid);
  EXPECT_NEAR(exact_age.latest_age_s, 0.20, 1.0e-12);

  const auto stale = history.query(0.7001, xy(0.2, 0.0));
  EXPECT_FALSE(stale.valid);
  EXPECT_EQ(stale.fallback_reason, Reason::kLatestEventStale);
}

TEST(FixedLagInnovationReconstruction, EveryEstimatorResetOrRejectInvalidatesSegment)
{
  const TargetStateUpdateStatus reset_statuses[] = {
    TargetStateUpdateStatus::kInitialized,
    TargetStateUpdateStatus::kReinitialized,
    TargetStateUpdateStatus::kRejectedInvalidInput,
    TargetStateUpdateStatus::kRejectedNonMonotonicTime,
    TargetStateUpdateStatus::kRejectedOutlier};
  for (const auto status : reset_statuses) {
    FixedLagInnovationReconstruction history;
    initialize(history);
    Eigen::Vector2d posterior = Eigen::Vector2d::Zero();
    for (std::uint64_t sequence = 1U; sequence <= 4U; ++sequence) {
      posterior += xy(0.01, 0.0);
      observe(history, sequence, 0.1 * static_cast<double>(sequence - 1U), posterior);
    }
    observe(history, 5U, 0.41, posterior, status);
    const auto result = history.query(0.41, xy(0.1, 0.0));
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.fallback_reason, Reason::kHistoryResetOrGap);
  }
}

TEST(FixedLagInnovationReconstruction, SequenceGapDuplicateAndNonmonotonicSampleFailClosed)
{
  FixedLagInnovationReconstruction history;
  initialize(history);
  observe(history, 1U, 0.0, xy(0.1, 0.0));
  observe(history, 3U, 0.1, xy(0.2, 0.0));
  auto result = history.query(0.1, xy(0.0, 0.0));
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.fallback_reason, Reason::kHistoryResetOrGap);

  history.reset();
  initialize(history);
  observe(history, 1U, 0.0, xy(0.1, 0.0));
  observe(history, 1U, 0.1, xy(0.2, 0.0));
  result = history.query(0.1, xy(0.0, 0.0));
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.fallback_reason, Reason::kHistoryResetOrGap);

  history.reset();
  initialize(history);
  observe(history, 1U, 0.0, xy(0.1, 0.0), TargetStateUpdateStatus::kUpdated, 1.0);
  observe(history, 2U, 0.1, xy(0.2, 0.0), TargetStateUpdateStatus::kUpdated, 0.9);
  result = history.query(0.1, xy(0.0, 0.0));
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.fallback_reason, Reason::kHistoryResetOrGap);
}

TEST(FixedLagInnovationReconstruction, NonfiniteInputsFailClosed)
{
  FixedLagInnovationReconstruction history;
  initialize(history);
  history.observe(
    1U,
    0.0,
    0.0,
    TargetStateUpdateStatus::kUpdated,
    xy(std::numeric_limits<double>::quiet_NaN(), 0.0));
  auto result = history.query(0.0, xy(0.1, 0.0));
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.fallback_reason, Reason::kHistoryResetOrGap);

  result = history.query(
    0.0,
    xy(std::numeric_limits<double>::infinity(), 0.0));
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.fallback_reason, Reason::kProductionInputInvalid);
  EXPECT_TRUE(result.shadow_relative_velocity_xy.allFinite());
}

TEST(FixedLagInnovationReconstruction, RejectedEstimateBecomesNextInternalVelocityBaseline)
{
  FixedLagInnovationReconstruction history;
  initialize(history, 0U, -0.1, xy(0.0, 0.0));
  observe(history, 1U, 0.0, xy(1.0, 0.0));
  observe(
    history,
    2U,
    0.1,
    xy(5.0, 0.0),
    TargetStateUpdateStatus::kRejectedOutlier);

  // After the reject, every accepted posterior increases by exactly 1 m/s. If the
  // rejected posterior were not stored as the internal baseline, the first correction
  // in this new segment would incorrectly be 5 m/s instead of 1 m/s.
  observe(history, 3U, 0.2, xy(6.0, 0.0));
  observe(history, 4U, 0.3, xy(7.0, 0.0));
  observe(history, 5U, 0.4, xy(8.0, 0.0));
  observe(history, 6U, 0.5, xy(9.0, 0.0));
  observe(history, 7U, 0.6, xy(10.0, 0.0));

  const auto result = history.query(0.60, xy(0.0, 0.0));
  ASSERT_TRUE(result.valid);
  EXPECT_DOUBLE_EQ(result.old_sum_xy.x(), 1.0);
  EXPECT_DOUBLE_EQ(result.recent_sum_xy.x(), 3.0);
  EXPECT_EQ(result.old_count, 1);
  EXPECT_EQ(result.recent_count, 3);
}

TEST(FixedLagInnovationReconstruction, FrozenFormulaAndIdentityFallbackAreExact)
{
  FixedLagInnovationReconstruction empty;
  const Eigen::Vector2d production = xy(0.25, -0.15);
  const auto fallback = empty.query(1.0, production);
  EXPECT_FALSE(fallback.valid);
  EXPECT_EQ(fallback.fallback_reason, Reason::kNoEstimatorEvent);
  EXPECT_TRUE(fallback.reconstruction_xy.isZero(0.0));
  EXPECT_TRUE(fallback.shadow_relative_velocity_xy.isApprox(production, 0.0));

  FixedLagInnovationReconstruction history;
  initialize(history);
  Eigen::Vector2d posterior = Eigen::Vector2d::Zero();
  const Eigen::Vector2d corrections[] = {
    xy(0.0, 0.0), xy(0.10, -0.02), xy(0.20, 0.04),
    xy(-0.03, 0.08), xy(0.05, -0.01)};
  for (std::size_t index = 0; index < 5; ++index) {
    posterior += corrections[index];
    observe(history, index + 1U, 0.1 * static_cast<double>(index), posterior);
  }
  const auto result = history.query(0.40, production);
  ASSERT_TRUE(result.valid);
  const Eigen::Vector2d expected =
    FixedLagInnovationReconstruction::kRecentWeight * result.recent_sum_xy +
    FixedLagInnovationReconstruction::kOldWeight * result.old_sum_xy;
  EXPECT_TRUE(result.reconstruction_xy.isApprox(expected, 1.0e-15));
  EXPECT_TRUE(
    result.shadow_relative_velocity_xy.isApprox(production + expected, 1.0e-15));
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
