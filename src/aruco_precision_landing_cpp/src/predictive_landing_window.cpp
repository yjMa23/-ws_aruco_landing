// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/predictive_landing_window.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace aruco_precision_landing_cpp
{
namespace
{

constexpr double kTimeToleranceS = 1.0e-9;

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
  PredictiveLandingWindowRejectReason reason)
{
  reasons |= predictive_landing_window_reason_mask(reason);
}

bool finite_vector(const Eigen::Vector3d & vector)
{
  return vector.allFinite();
}

bool valid_point(const DeckMotionPredictionPoint & point)
{
  if (!finite_non_negative(point.relative_time_s) ||
    !finite_vector(point.position_ned_m) ||
    !finite_vector(point.velocity_ned_mps) ||
    !finite_vector(point.acceleration_ned_mps2) ||
    !finite_vector(point.angular_velocity_ned_radps) ||
    !finite_vector(point.angular_acceleration_ned_radps2))
  {
    return false;
  }

  const auto & quaternion = point.orientation_deck_to_ned;
  const double norm = quaternion.norm();
  return quaternion.coeffs().allFinite() && std::isfinite(norm) && norm > 1.0e-9;
}

}  // namespace

PredictiveLandingWindow::PredictiveLandingWindow(
  const PredictiveLandingWindowParameters & parameters)
: parameters_(parameters)
{
  if (!finite_non_negative(parameters_.max_prediction_age_s) ||
    !finite_non_negative(parameters_.future_tilt_trusted_horizon_s) ||
    !finite_non_negative(parameters_.future_vertical_velocity_trusted_horizon_s) ||
    !finite_non_negative(parameters_.future_angular_velocity_trusted_horizon_s))
  {
    throw std::invalid_argument(
            "predictive landing-window ages and horizons must be finite and non-negative");
  }

  if (parameters_.future_tilt_enabled &&
    (!finite_positive(parameters_.future_tilt_trusted_horizon_s) ||
    !finite_positive(parameters_.future_max_tilt_rad) ||
    !finite_non_negative(parameters_.future_tilt_guard_margin_start_rad) ||
    !finite_non_negative(parameters_.future_tilt_guard_margin_end_rad) ||
    parameters_.future_tilt_guard_margin_end_rad + kTimeToleranceS <
    parameters_.future_tilt_guard_margin_start_rad ||
    parameters_.future_tilt_guard_margin_end_rad >= parameters_.future_max_tilt_rad))
  {
    throw std::invalid_argument(
            "future tilt horizon/limit/margins are invalid when enabled");
  }
  if (parameters_.future_vertical_velocity_enabled &&
    (!finite_positive(parameters_.future_vertical_velocity_trusted_horizon_s) ||
    !finite_positive(parameters_.future_max_abs_vertical_velocity_mps)))
  {
    throw std::invalid_argument(
            "future vertical-velocity horizon and limit must be finite and positive when enabled");
  }
  if (parameters_.future_angular_velocity_enabled &&
    (!finite_positive(parameters_.future_angular_velocity_trusted_horizon_s) ||
    !finite_positive(parameters_.future_max_angular_speed_radps)))
  {
    throw std::invalid_argument(
            "future angular-velocity horizon and limit must be finite and positive when enabled");
  }
}

PredictiveLandingWindowResult PredictiveLandingWindow::evaluate(
  const PredictiveLandingWindowInput & input) const
{
  PredictiveLandingWindowResult result;
  std::uint32_t hard_reasons = predictive_landing_window_reason_mask(
    PredictiveLandingWindowRejectReason::kNone);

  if (!input.reactive_window_open) {
    add_reason(hard_reasons, PredictiveLandingWindowRejectReason::kCurrentReadinessInvalid);
  }
  if (!input.prediction_valid || input.prediction_points.empty()) {
    add_reason(hard_reasons, PredictiveLandingWindowRejectReason::kPredictionMissing);
  }
  if (!finite_non_negative(input.prediction_age_s) ||
    input.prediction_age_s > parameters_.max_prediction_age_s)
  {
    add_reason(hard_reasons, PredictiveLandingWindowRejectReason::kPredictionStale);
  }
  if (input.angular_motion_tail_alarm) {
    add_reason(hard_reasons, PredictiveLandingWindowRejectReason::kAngularMotionAlarm);
  }

  const bool any_future_quantity = parameters_.future_tilt_enabled ||
    parameters_.future_vertical_velocity_enabled ||
    parameters_.future_angular_velocity_enabled;
  if (!any_future_quantity) {
    add_reason(hard_reasons, PredictiveLandingWindowRejectReason::kNoTrustedFutureQuantity);
  }

  double maximum_trusted_horizon_s = 0.0;
  double joint_trusted_horizon_s = std::numeric_limits<double>::infinity();
  const auto add_horizon = [&](bool enabled, double horizon_s) {
      if (!enabled) {
        return;
      }
      maximum_trusted_horizon_s = std::max(maximum_trusted_horizon_s, horizon_s);
      joint_trusted_horizon_s = std::min(joint_trusted_horizon_s, horizon_s);
    };
  add_horizon(parameters_.future_tilt_enabled, parameters_.future_tilt_trusted_horizon_s);
  add_horizon(
    parameters_.future_vertical_velocity_enabled,
    parameters_.future_vertical_velocity_trusted_horizon_s);
  add_horizon(
    parameters_.future_angular_velocity_enabled,
    parameters_.future_angular_velocity_trusted_horizon_s);

  double previous_time_s = -1.0;
  for (const auto & point : input.prediction_points) {
    if (!valid_point(point)) {
      add_reason(hard_reasons, PredictiveLandingWindowRejectReason::kInvalidPredictionPoint);
      result.reject_reasons = hard_reasons;
      return result;
    }
    if (previous_time_s >= 0.0 &&
      point.relative_time_s <= previous_time_s + kTimeToleranceS)
    {
      add_reason(hard_reasons, PredictiveLandingWindowRejectReason::kInvalidTimeOrdering);
      result.reject_reasons = hard_reasons;
      return result;
    }
    previous_time_s = point.relative_time_s;
  }

  if (!input.prediction_points.empty() && any_future_quantity) {
    result.evaluated_horizon_s = std::min(
      maximum_trusted_horizon_s, input.prediction_points.back().relative_time_s);
    if (input.prediction_points.front().relative_time_s > kTimeToleranceS ||
      input.prediction_points.back().relative_time_s + kTimeToleranceS <
      maximum_trusted_horizon_s)
    {
      add_reason(
        hard_reasons,
        PredictiveLandingWindowRejectReason::kTrajectoryCoverageInsufficient);
    }
  }

  if (hard_reasons != predictive_landing_window_reason_mask(
      PredictiveLandingWindowRejectReason::kNone))
  {
    result.reject_reasons = hard_reasons;
    return result;
  }

  std::uint32_t observed_unsafe_reasons = predictive_landing_window_reason_mask(
    PredictiveLandingWindowRejectReason::kNone);
  for (const auto & point : input.prediction_points) {
    if (point.relative_time_s > maximum_trusted_horizon_s + kTimeToleranceS) {
      break;
    }

    std::uint32_t point_reasons = predictive_landing_window_reason_mask(
      PredictiveLandingWindowRejectReason::kNone);
    if (parameters_.future_tilt_enabled &&
      point.relative_time_s <= parameters_.future_tilt_trusted_horizon_s + kTimeToleranceS)
    {
      const Eigen::Quaterniond orientation = point.orientation_deck_to_ned.normalized();
      const Eigen::Vector3d deck_up_ned = orientation * Eigen::Vector3d::UnitZ();
      const double tilt_rad = std::acos(std::clamp(-deck_up_ned.z(), -1.0, 1.0));
      result.max_future_tilt_rad = std::max(result.max_future_tilt_rad, tilt_rad);
      const double horizon_ratio = std::clamp(
        point.relative_time_s / parameters_.future_tilt_trusted_horizon_s, 0.0, 1.0);
      const double guard_margin_rad =
        parameters_.future_tilt_guard_margin_start_rad + horizon_ratio *
        (parameters_.future_tilt_guard_margin_end_rad -
        parameters_.future_tilt_guard_margin_start_rad);
      if (tilt_rad + guard_margin_rad > parameters_.future_max_tilt_rad) {
        add_reason(point_reasons, PredictiveLandingWindowRejectReason::kFutureTiltUnsafe);
      }
    }
    if (parameters_.future_vertical_velocity_enabled &&
      point.relative_time_s <=
      parameters_.future_vertical_velocity_trusted_horizon_s + kTimeToleranceS)
    {
      const double vertical_speed_mps = std::abs(point.velocity_ned_mps.z());
      result.max_abs_future_vertical_velocity_mps = std::max(
        result.max_abs_future_vertical_velocity_mps, vertical_speed_mps);
      if (vertical_speed_mps > parameters_.future_max_abs_vertical_velocity_mps) {
        add_reason(
          point_reasons, PredictiveLandingWindowRejectReason::kFutureVerticalMotionUnsafe);
      }
    }
    if (parameters_.future_angular_velocity_enabled &&
      point.relative_time_s <=
      parameters_.future_angular_velocity_trusted_horizon_s + kTimeToleranceS)
    {
      const double angular_speed_radps = point.angular_velocity_ned_radps.norm();
      result.max_future_angular_speed_radps = std::max(
        result.max_future_angular_speed_radps, angular_speed_radps);
      if (angular_speed_radps > parameters_.future_max_angular_speed_radps) {
        add_reason(
          point_reasons, PredictiveLandingWindowRejectReason::kFutureAngularMotionUnsafe);
      }
    }

    if (point_reasons != predictive_landing_window_reason_mask(
        PredictiveLandingWindowRejectReason::kNone))
    {
      observed_unsafe_reasons |= point_reasons;
      if (!result.earliest_unsafe_time_valid) {
        result.earliest_unsafe_time_s = point.relative_time_s;
        result.earliest_unsafe_time_valid = true;
      }
    }
  }

  result.reject_reasons = observed_unsafe_reasons;
  if (observed_unsafe_reasons == predictive_landing_window_reason_mask(
      PredictiveLandingWindowRejectReason::kNone))
  {
    result.window_open = true;
    result.future_conditions_satisfied = true;
    result.safe_duration_s = joint_trusted_horizon_s;
  } else {
    result.safe_duration_s = result.earliest_unsafe_time_valid ?
      std::min(result.earliest_unsafe_time_s, joint_trusted_horizon_s) : 0.0;
  }
  return result;
}

void PredictiveLandingWindow::reset()
{
  // 第一版没有跨周期状态；显式 no-op 保证 reset 后输出仍完全确定。
}

}  // namespace aruco_precision_landing_cpp
