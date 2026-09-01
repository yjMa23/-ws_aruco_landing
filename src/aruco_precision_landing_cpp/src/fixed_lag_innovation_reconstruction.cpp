// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/fixed_lag_innovation_reconstruction.hpp"

#include <cmath>

namespace aruco_precision_landing_cpp
{

namespace
{

bool finite_vector(const Eigen::Vector2d & value)
{
  return value.allFinite();
}

}  // namespace

void FixedLagInnovationReconstruction::observe(
  std::uint64_t sequence,
  double receipt_time_s,
  double sample_time_s,
  TargetStateUpdateStatus status,
  const std::optional<Eigen::Vector2d> & posterior_velocity_xy)
{
  have_observed_event_ = true;

  const bool times_finite =
    std::isfinite(receipt_time_s) && std::isfinite(sample_time_s);
  const bool sequence_contiguous =
    !last_sequence_.has_value() || sequence == *last_sequence_ + 1U;
  const bool sample_monotonic =
    !last_sample_time_s_.has_value() ||
    sample_time_s > *last_sample_time_s_ + kTimeToleranceS;
  const bool receipt_monotonic =
    !last_receipt_time_s_.has_value() ||
    receipt_time_s >= *last_receipt_time_s_ - kTimeToleranceS;
  const bool estimate_valid =
    posterior_velocity_xy.has_value() && finite_vector(*posterior_velocity_xy);

  bool correction_valid = false;
  Eigen::Vector2d correction_xy = Eigen::Vector2d::Zero();
  if (times_finite && sequence_contiguous && sample_monotonic && receipt_monotonic &&
    status == TargetStateUpdateStatus::kUpdated && estimate_valid &&
    previous_internal_velocity_xy_.has_value())
  {
    correction_xy = *posterior_velocity_xy - *previous_internal_velocity_xy_;
    correction_valid = finite_vector(correction_xy);
  }

  if (!correction_valid) {
    invalidate_segment();
  } else {
    if (!continuous_segment_start_time_s_.has_value()) {
      continuous_segment_start_time_s_ = receipt_time_s;
    }
    accepted_events_.push_back(AcceptedEvent{receipt_time_s, correction_xy});
    latest_event_continuous_update_ = true;
    prune_history(receipt_time_s);
  }

  // 与 frozen replay parser 一致：只要 update result 仍带有限 posterior，就把它作为下一次
  // accepted correction 的内部前态；reject 本身仍会清空连续 history segment。
  if (estimate_valid) {
    previous_internal_velocity_xy_ = *posterior_velocity_xy;
  } else {
    previous_internal_velocity_xy_.reset();
  }

  last_sequence_ = sequence;
  if (std::isfinite(sample_time_s)) {
    last_sample_time_s_ = sample_time_s;
  } else {
    last_sample_time_s_.reset();
  }
  if (std::isfinite(receipt_time_s)) {
    last_receipt_time_s_ = receipt_time_s;
  } else {
    last_receipt_time_s_.reset();
  }
}

FixedLagInnovationQueryResult FixedLagInnovationReconstruction::query(
  double query_time_s,
  const Eigen::Vector2d & production_relative_velocity_xy) const
{
  FixedLagInnovationQueryResult result;
  result.shadow_relative_velocity_xy = production_relative_velocity_xy;

  if (!std::isfinite(query_time_s) || !finite_vector(production_relative_velocity_xy)) {
    result.fallback_reason = FixedLagInnovationFallbackReason::kProductionInputInvalid;
    if (!finite_vector(result.shadow_relative_velocity_xy)) {
      result.shadow_relative_velocity_xy.setZero();
    }
    return result;
  }
  if (!have_observed_event_) {
    result.fallback_reason = FixedLagInnovationFallbackReason::kNoEstimatorEvent;
    return result;
  }
  if (!latest_event_continuous_update_ || accepted_events_.empty() ||
    !continuous_segment_start_time_s_.has_value())
  {
    result.fallback_reason = FixedLagInnovationFallbackReason::kHistoryResetOrGap;
    return result;
  }

  const double latest_age_s = query_time_s - accepted_events_.back().receipt_time_s;
  if (!std::isfinite(latest_age_s)) {
    result.fallback_reason = FixedLagInnovationFallbackReason::kNonfiniteHistory;
    return result;
  }
  result.latest_age_valid = true;
  result.latest_age_s = latest_age_s;
  if (latest_age_s < -kTimeToleranceS ||
    latest_age_s > kLatestEventMaxAgeS + kTimeToleranceS)
  {
    result.fallback_reason = latest_age_s > 0.0 ?
      FixedLagInnovationFallbackReason::kLatestEventStale :
      FixedLagInnovationFallbackReason::kHistoryResetOrGap;
    return result;
  }

  const double oldest_boundary_s = query_time_s - kHistoryWindowS;
  if (*continuous_segment_start_time_s_ > oldest_boundary_s + kTimeToleranceS) {
    result.fallback_reason =
      FixedLagInnovationFallbackReason::kInsufficientHistoryCoverage;
    return result;
  }

  const double recent_boundary_s = query_time_s - kRecentBoundaryS;
  for (const auto & event : accepted_events_) {
    if (event.receipt_time_s <= oldest_boundary_s + kTimeToleranceS ||
      event.receipt_time_s > query_time_s + kTimeToleranceS)
    {
      continue;
    }
    if (!std::isfinite(event.receipt_time_s) || !finite_vector(event.correction_xy)) {
      result.fallback_reason = FixedLagInnovationFallbackReason::kNonfiniteHistory;
      return result;
    }
    if (event.receipt_time_s >= recent_boundary_s - kTimeToleranceS) {
      result.recent_sum_xy += event.correction_xy;
      ++result.recent_count;
    } else {
      result.old_sum_xy += event.correction_xy;
      ++result.old_count;
    }
  }

  if (result.recent_count <= 0 || !finite_vector(result.recent_sum_xy) ||
    !finite_vector(result.old_sum_xy))
  {
    result.fallback_reason = FixedLagInnovationFallbackReason::kNonfiniteHistory;
    return result;
  }

  result.reconstruction_xy =
    kRecentWeight * result.recent_sum_xy + kOldWeight * result.old_sum_xy;
  if (!finite_vector(result.reconstruction_xy)) {
    result.reconstruction_xy.setZero();
    result.fallback_reason = FixedLagInnovationFallbackReason::kNonfiniteHistory;
    return result;
  }
  result.shadow_relative_velocity_xy =
    production_relative_velocity_xy + result.reconstruction_xy;
  if (!finite_vector(result.shadow_relative_velocity_xy)) {
    result.shadow_relative_velocity_xy = production_relative_velocity_xy;
    result.reconstruction_xy.setZero();
    result.fallback_reason = FixedLagInnovationFallbackReason::kNonfiniteHistory;
    return result;
  }

  result.valid = true;
  result.fallback_reason = FixedLagInnovationFallbackReason::kNone;
  return result;
}

void FixedLagInnovationReconstruction::reset()
{
  accepted_events_.clear();
  previous_internal_velocity_xy_.reset();
  last_sequence_.reset();
  last_sample_time_s_.reset();
  last_receipt_time_s_.reset();
  continuous_segment_start_time_s_.reset();
  have_observed_event_ = false;
  latest_event_continuous_update_ = false;
}

void FixedLagInnovationReconstruction::invalidate_segment()
{
  accepted_events_.clear();
  continuous_segment_start_time_s_.reset();
  latest_event_continuous_update_ = false;
}

void FixedLagInnovationReconstruction::prune_history(double newest_receipt_time_s)
{
  // latest event 允许最多 0.20 s age，因此保留 0.65 s 足以覆盖任一有效 query 的完整
  // 0.40 s open-left history，同时避免无界积累一次任务的所有视觉更新。
  constexpr double kStorageWindowS = 0.65;
  const double keep_after_s = newest_receipt_time_s - kStorageWindowS;
  while (!accepted_events_.empty() &&
    accepted_events_.front().receipt_time_s < keep_after_s - kTimeToleranceS)
  {
    accepted_events_.pop_front();
  }
}

}  // namespace aruco_precision_landing_cpp
