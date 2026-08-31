// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/predictive_landing_window.hpp"

#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;

bool has_reason(
  std::uint32_t mask,
  PredictiveLandingWindowRejectReason reason)
{
  return (mask & predictive_landing_window_reason_mask(reason)) != 0U;
}

Eigen::Quaterniond deck_orientation(double tilt_deg = 0.0)
{
  const Eigen::Quaterniond neutral(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX()));
  const Eigen::Quaterniond tilt(
    Eigen::AngleAxisd(tilt_deg * kDegreesToRadians, Eigen::Vector3d::UnitY()));
  return (tilt * neutral).normalized();
}

DeckMotionPredictionPoint point(
  double time_s,
  double tilt_deg = 0.0,
  double vertical_velocity_mps = 0.0,
  double angular_speed_degps = 0.0)
{
  DeckMotionPredictionPoint value;
  value.relative_time_s = time_s;
  value.position_ned_m = Eigen::Vector3d(0.0, 0.0, 5.0);
  value.velocity_ned_mps = Eigen::Vector3d(0.0, 0.0, vertical_velocity_mps);
  value.orientation_deck_to_ned = deck_orientation(tilt_deg);
  value.angular_velocity_ned_radps = Eigen::Vector3d(
    angular_speed_degps * kDegreesToRadians, 0.0, 0.0);
  value.trusted = true;
  return value;
}

std::vector<DeckMotionPredictionPoint> all_safe_points(double horizon_s = 0.70)
{
  std::vector<DeckMotionPredictionPoint> points;
  const int steps = static_cast<int>(std::lround(horizon_s / 0.05));
  for (int index = 0; index <= steps; ++index) {
    points.push_back(point(0.05 * static_cast<double>(index)));
  }
  return points;
}

PredictiveLandingWindowParameters tilt_parameters(double horizon_s = 0.70)
{
  PredictiveLandingWindowParameters parameters;
  parameters.future_tilt_enabled = true;
  parameters.future_tilt_trusted_horizon_s = horizon_s;
  return parameters;
}

PredictiveLandingWindowInput valid_input(double trajectory_horizon_s = 0.70)
{
  PredictiveLandingWindowInput input;
  input.reactive_window_open = true;
  input.prediction_valid = true;
  input.prediction_age_s = 0.05;
  input.prediction_points = all_safe_points(trajectory_horizon_s);
  return input;
}

TEST(PredictiveLandingWindowTest, SafeTrustedLookaheadOpensOnlyAfterReactiveWindow)
{
  PredictiveLandingWindow window(tilt_parameters());
  const auto result = window.evaluate(valid_input());

  EXPECT_TRUE(result.window_open);
  EXPECT_TRUE(result.future_conditions_satisfied);
  EXPECT_NEAR(result.safe_duration_s, 0.70, 1.0e-12);
  EXPECT_NEAR(result.evaluated_horizon_s, 0.70, 1.0e-12);
  EXPECT_FALSE(result.earliest_unsafe_time_valid);
  EXPECT_EQ(result.reject_reasons, 0U);
}

TEST(PredictiveLandingWindowTest, ReactiveWindowClosedCannotBeOpenedByPrediction)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.reactive_window_open = false;

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons,
    PredictiveLandingWindowRejectReason::kCurrentReadinessInvalid));
}

TEST(PredictiveLandingWindowTest, FutureTiltVetoesBeforeCurrentThresholdWouldChange)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.prediction_points[8] = point(0.40, 6.0);

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictiveLandingWindowRejectReason::kFutureTiltUnsafe));
  EXPECT_TRUE(result.earliest_unsafe_time_valid);
  EXPECT_NEAR(result.earliest_unsafe_time_s, 0.40, 1.0e-12);
  EXPECT_NEAR(result.safe_duration_s, 0.40, 1.0e-12);
  EXPECT_GT(result.max_future_tilt_rad, 5.0 * kDegreesToRadians);
}

TEST(PredictiveLandingWindowTest, HorizonDependentTiltGuardUsesFrozenMarginEnvelope)
{
  auto parameters = tilt_parameters();
  parameters.future_tilt_guard_margin_start_rad = 0.50 * kDegreesToRadians;
  parameters.future_tilt_guard_margin_end_rad = 2.00 * kDegreesToRadians;
  PredictiveLandingWindow window(parameters);

  auto safe_input = valid_input();
  safe_input.prediction_points.back() = point(0.70, 3.0);
  const auto safe_result = window.evaluate(safe_input);
  EXPECT_TRUE(safe_result.window_open);

  auto unsafe_input = valid_input();
  unsafe_input.prediction_points.back() = point(0.70, 3.01);
  const auto unsafe_result = window.evaluate(unsafe_input);
  EXPECT_FALSE(unsafe_result.window_open);
  EXPECT_TRUE(has_reason(
    unsafe_result.reject_reasons, PredictiveLandingWindowRejectReason::kFutureTiltUnsafe));
  EXPECT_NEAR(unsafe_result.earliest_unsafe_time_s, 0.70, 1.0e-12);
}

TEST(PredictiveLandingWindowTest, TiltGuardMarginInterpolatesWithHorizon)
{
  auto parameters = tilt_parameters();
  parameters.future_tilt_guard_margin_start_rad = 0.50 * kDegreesToRadians;
  parameters.future_tilt_guard_margin_end_rad = 2.00 * kDegreesToRadians;
  PredictiveLandingWindow window(parameters);
  auto input = valid_input();
  input.prediction_points[7] = point(0.35, 3.76);

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_NEAR(result.earliest_unsafe_time_s, 0.35, 1.0e-12);
}

TEST(PredictiveLandingWindowTest, UnsafePointBeyondQuantityTrustedHorizonIsIgnored)
{
  PredictiveLandingWindow window(tilt_parameters(0.70));
  auto input = valid_input(1.00);
  input.prediction_points[16] = point(0.80, 10.0);

  const auto result = window.evaluate(input);

  EXPECT_TRUE(result.window_open);
  EXPECT_FALSE(result.earliest_unsafe_time_valid);
  EXPECT_NEAR(result.evaluated_horizon_s, 0.70, 1.0e-12);
}

TEST(PredictiveLandingWindowTest, VerticalVelocityUsesItsOwnTrustedHorizon)
{
  auto parameters = tilt_parameters(0.70);
  parameters.future_vertical_velocity_enabled = true;
  parameters.future_vertical_velocity_trusted_horizon_s = 0.25;
  PredictiveLandingWindow window(parameters);
  auto input = valid_input();
  input.prediction_points[4] = point(0.20, 0.0, 0.61);

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons,
    PredictiveLandingWindowRejectReason::kFutureVerticalMotionUnsafe));
  EXPECT_NEAR(result.earliest_unsafe_time_s, 0.20, 1.0e-12);
  EXPECT_NEAR(result.evaluated_horizon_s, 0.70, 1.0e-12);
}

TEST(PredictiveLandingWindowTest, VerticalVelocityBeyondItsHorizonDoesNotVetoTiltLookahead)
{
  auto parameters = tilt_parameters(0.70);
  parameters.future_vertical_velocity_enabled = true;
  parameters.future_vertical_velocity_trusted_horizon_s = 0.25;
  PredictiveLandingWindow window(parameters);
  auto input = valid_input();
  input.prediction_points[6] = point(0.30, 0.0, 0.80);

  const auto result = window.evaluate(input);

  EXPECT_TRUE(result.window_open);
  EXPECT_NEAR(result.safe_duration_s, 0.25, 1.0e-12);
  EXPECT_NEAR(result.evaluated_horizon_s, 0.70, 1.0e-12);
}

TEST(PredictiveLandingWindowTest, FutureAngularMotionUsesItsOwnTrustedHorizon)
{
  auto parameters = tilt_parameters(0.70);
  parameters.future_angular_velocity_enabled = true;
  parameters.future_angular_velocity_trusted_horizon_s = 0.20;
  PredictiveLandingWindow window(parameters);
  auto input = valid_input();
  input.prediction_points[3] = point(0.15, 0.0, 0.0, 46.0);

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons,
    PredictiveLandingWindowRejectReason::kFutureAngularMotionUnsafe));
  EXPECT_NEAR(result.earliest_unsafe_time_s, 0.15, 1.0e-12);
}

TEST(PredictiveLandingWindowTest, AngularTailAlarmAlwaysFailsClosed)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.angular_motion_tail_alarm = true;

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictiveLandingWindowRejectReason::kAngularMotionAlarm));
}

TEST(PredictiveLandingWindowTest, PredictionMissingFailsClosed)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.prediction_valid = false;
  input.prediction_points.clear();

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictiveLandingWindowRejectReason::kPredictionMissing));
}

TEST(PredictiveLandingWindowTest, StalePredictionFailsClosed)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.prediction_age_s = 0.201;

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictiveLandingWindowRejectReason::kPredictionStale));
}

TEST(PredictiveLandingWindowTest, NonfinitePointFailsClosed)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.prediction_points[2].velocity_ned_mps.x() =
    std::numeric_limits<double>::quiet_NaN();

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictiveLandingWindowRejectReason::kInvalidPredictionPoint));
}

TEST(PredictiveLandingWindowTest, InvalidQuaternionFailsClosed)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.prediction_points[1].orientation_deck_to_ned = Eigen::Quaterniond(0.0, 0.0, 0.0, 0.0);

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictiveLandingWindowRejectReason::kInvalidPredictionPoint));
}

TEST(PredictiveLandingWindowTest, TrajectoryShorterThanTrustedHorizonFailsClosed)
{
  PredictiveLandingWindow window(tilt_parameters(0.70));
  const auto result = window.evaluate(valid_input(0.60));

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons,
    PredictiveLandingWindowRejectReason::kTrajectoryCoverageInsufficient));
  EXPECT_NEAR(result.evaluated_horizon_s, 0.60, 1.0e-12);
}

TEST(PredictiveLandingWindowTest, TrajectoryExactlyCoversTrustedHorizonOpens)
{
  PredictiveLandingWindow window(tilt_parameters(0.70));
  const auto result = window.evaluate(valid_input(0.70));

  EXPECT_TRUE(result.window_open);
  EXPECT_NEAR(result.evaluated_horizon_s, 0.70, 1.0e-12);
}

TEST(PredictiveLandingWindowTest, MissingZeroTimeOriginFailsCoverage)
{
  PredictiveLandingWindow window(tilt_parameters(0.70));
  auto input = valid_input();
  input.prediction_points.erase(input.prediction_points.begin());

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons,
    PredictiveLandingWindowRejectReason::kTrajectoryCoverageInsufficient));
}

TEST(PredictiveLandingWindowTest, RegressedTimeFailsClosed)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.prediction_points[2].relative_time_s = 0.01;

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictiveLandingWindowRejectReason::kInvalidTimeOrdering));
}

TEST(PredictiveLandingWindowTest, DuplicateRelativeTimeFailsClosed)
{
  PredictiveLandingWindow window(tilt_parameters());
  auto input = valid_input();
  input.prediction_points[2].relative_time_s = input.prediction_points[1].relative_time_s;

  const auto result = window.evaluate(input);

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictiveLandingWindowRejectReason::kInvalidTimeOrdering));
}

TEST(PredictiveLandingWindowTest, NoEnabledFutureQuantityFailsClosed)
{
  PredictiveLandingWindow window(PredictiveLandingWindowParameters{});
  const auto result = window.evaluate(valid_input());

  EXPECT_FALSE(result.window_open);
  EXPECT_TRUE(has_reason(
    result.reject_reasons,
    PredictiveLandingWindowRejectReason::kNoTrustedFutureQuantity));
}

TEST(PredictiveLandingWindowTest, ResetPreservesDeterministicRepeatability)
{
  PredictiveLandingWindow window(tilt_parameters());
  const auto input = valid_input();
  const auto before = window.evaluate(input);

  window.reset();
  const auto after = window.evaluate(input);

  EXPECT_EQ(before.window_open, after.window_open);
  EXPECT_EQ(before.future_conditions_satisfied, after.future_conditions_satisfied);
  EXPECT_DOUBLE_EQ(before.safe_duration_s, after.safe_duration_s);
  EXPECT_DOUBLE_EQ(before.evaluated_horizon_s, after.evaluated_horizon_s);
  EXPECT_EQ(before.reject_reasons, after.reject_reasons);
}

TEST(PredictiveLandingWindowTest, RejectsInvalidParameters)
{
  auto parameters = tilt_parameters();
  parameters.future_tilt_trusted_horizon_s = 0.0;
  EXPECT_THROW((void)PredictiveLandingWindow(parameters), std::invalid_argument);

  parameters = tilt_parameters();
  parameters.future_max_tilt_rad = 0.0;
  EXPECT_THROW((void)PredictiveLandingWindow(parameters), std::invalid_argument);

  parameters = tilt_parameters();
  parameters.future_tilt_guard_margin_start_rad = 2.0 * kDegreesToRadians;
  parameters.future_tilt_guard_margin_end_rad = 1.0 * kDegreesToRadians;
  EXPECT_THROW((void)PredictiveLandingWindow(parameters), std::invalid_argument);

  parameters = tilt_parameters();
  parameters.future_tilt_guard_margin_end_rad = 5.0 * kDegreesToRadians;
  EXPECT_THROW((void)PredictiveLandingWindow(parameters), std::invalid_argument);

  parameters = PredictiveLandingWindowParameters{};
  parameters.future_vertical_velocity_enabled = true;
  parameters.future_vertical_velocity_trusted_horizon_s = 0.25;
  parameters.future_max_abs_vertical_velocity_mps =
    std::numeric_limits<double>::infinity();
  EXPECT_THROW((void)PredictiveLandingWindow(parameters), std::invalid_argument);
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
