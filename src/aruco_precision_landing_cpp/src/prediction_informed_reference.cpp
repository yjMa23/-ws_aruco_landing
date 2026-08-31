// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/prediction_informed_reference.hpp"

#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp
{
namespace
{

constexpr double kTimeToleranceS = 1.0e-6;

bool finite_non_negative(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

bool finite_positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

void add_reason(
  std::uint32_t & reasons,
  PredictionInformedReferenceRejectReason reason)
{
  reasons |= prediction_informed_reference_reason_mask(reason);
}

}  // namespace

PredictionInformedReference::PredictionInformedReference(
  const PredictionInformedReferenceParameters & parameters)
: parameters_(parameters)
{
  if (!finite_positive(parameters_.lookahead_s) ||
    !finite_positive(parameters_.horizontal_position_trusted_horizon_s) ||
    !finite_non_negative(parameters_.max_prediction_age_s))
  {
    throw std::invalid_argument(
            "prediction-informed reference parameters must be finite with positive horizons");
  }
  if (parameters_.lookahead_s >
    parameters_.horizontal_position_trusted_horizon_s + kTimeToleranceS)
  {
    throw std::invalid_argument(
            "prediction-informed reference lookahead must not exceed trusted horizon");
  }
}

PredictionInformedReferenceResult PredictionInformedReference::evaluate(
  const PredictionInformedReferenceInput & input) const
{
  PredictionInformedReferenceResult result;
  std::uint32_t reasons = prediction_informed_reference_reason_mask(
    PredictionInformedReferenceRejectReason::kNone);

  if (!input.uav_position_xy_ned.allFinite()) {
    add_reason(reasons, PredictionInformedReferenceRejectReason::kInvalidUavPosition);
  }
  if (!input.prediction.has_value() || input.prediction->points.empty()) {
    add_reason(reasons, PredictionInformedReferenceRejectReason::kPredictionMissing);
    result.reject_reasons = reasons;
    return result;
  }

  const auto & prediction = *input.prediction;
  result.prediction_age_s = prediction.observation_age_s;
  if (!finite_non_negative(prediction.observation_age_s) ||
    prediction.observation_age_s > parameters_.max_prediction_age_s)
  {
    add_reason(reasons, PredictionInformedReferenceRejectReason::kPredictionStale);
  }

  double previous_time_s = -1.0;
  for (const auto & point : prediction.points) {
    if (!finite_non_negative(point.relative_time_s) ||
      !point.position_ned_m.allFinite() ||
      (previous_time_s >= 0.0 && point.relative_time_s <= previous_time_s + kTimeToleranceS))
    {
      add_reason(reasons, PredictionInformedReferenceRejectReason::kTrajectoryInvalid);
      result.reject_reasons = reasons;
      return result;
    }
    previous_time_s = point.relative_time_s;
  }

  if (prediction.points.front().relative_time_s > kTimeToleranceS ||
    prediction.points.back().relative_time_s + kTimeToleranceS < parameters_.lookahead_s)
  {
    add_reason(reasons, PredictionInformedReferenceRejectReason::kTrajectoryCoverageInsufficient);
  }

  std::optional<std::size_t> selected_index;
  for (std::size_t index = 0U; index < prediction.points.size(); ++index) {
    if (std::abs(prediction.points[index].relative_time_s - parameters_.lookahead_s) <=
      kTimeToleranceS)
    {
      selected_index = index;
      break;
    }
  }
  if (!selected_index.has_value()) {
    add_reason(reasons, PredictionInformedReferenceRejectReason::kRequestedSampleUnavailable);
  }

  if (reasons != prediction_informed_reference_reason_mask(
      PredictionInformedReferenceRejectReason::kNone))
  {
    result.reject_reasons = reasons;
    return result;
  }

  const auto & selected = prediction.points[*selected_index];
  if (selected.relative_time_s >
    parameters_.horizontal_position_trusted_horizon_s + kTimeToleranceS)
  {
    add_reason(reasons, PredictionInformedReferenceRejectReason::kRequestedSampleUnavailable);
    result.reject_reasons = reasons;
    return result;
  }

  result.reference_xy_ned =
    input.uav_position_xy_ned + selected.position_ned_m.head<2>();
  result.relative_future_deck_xy_ned = selected.position_ned_m.head<2>();
  result.selected_relative_time_s = selected.relative_time_s;
  result.selected_point_index = *selected_index;
  if (!result.reference_xy_ned.allFinite()) {
    add_reason(reasons, PredictionInformedReferenceRejectReason::kReferenceNonfinite);
    result.reject_reasons = reasons;
    return result;
  }

  result.valid = true;
  result.reject_reasons = reasons;
  return result;
}

}  // namespace aruco_precision_landing_cpp
