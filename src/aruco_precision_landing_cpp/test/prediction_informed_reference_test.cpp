// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/prediction_informed_reference.hpp"

#include <limits>
#include <optional>

#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp
{
namespace
{

bool has_reason(
  std::uint32_t mask,
  PredictionInformedReferenceRejectReason reason)
{
  return (mask & prediction_informed_reference_reason_mask(reason)) != 0U;
}

DeckMotionPrediction valid_prediction()
{
  DeckMotionPrediction prediction;
  prediction.observation_age_s = 0.05;
  prediction.trusted_horizon_s = 0.45;
  for (int index = 0; index <= 20; ++index) {
    DeckMotionPredictionPoint point;
    point.relative_time_s = 0.05 * static_cast<double>(index);
    point.position_ned_m = Eigen::Vector3d(
      1.0 + 0.2 * point.relative_time_s,
      -2.0 + 0.1 * point.relative_time_s,
      5.0);
    point.velocity_ned_mps = Eigen::Vector3d(0.2, 0.1, 0.0);
    point.acceleration_ned_mps2.setZero();
    point.orientation_deck_to_ned.setIdentity();
    point.angular_velocity_ned_radps.setZero();
    point.angular_acceleration_ned_radps2.setZero();
    point.trusted = point.relative_time_s <= 0.45;
    prediction.points.push_back(point);
  }
  return prediction;
}

PredictionInformedReferenceInput valid_input()
{
  PredictionInformedReferenceInput input;
  input.uav_position_xy_ned = Eigen::Vector2d(10.0, 20.0);
  input.prediction = valid_prediction();
  return input;
}

TEST(PredictionInformedReferenceTest, ConvertsRelativeFutureDeckPointToAbsoluteNedReference)
{
  PredictionInformedReference adapter(PredictionInformedReferenceParameters{});
  const auto result = adapter.evaluate(valid_input());

  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.reject_reasons, 0U);
  EXPECT_NEAR(result.selected_relative_time_s, 0.45, 1.0e-12);
  EXPECT_EQ(result.selected_point_index, 9U);
  EXPECT_NEAR(result.relative_future_deck_xy_ned.x(), 1.09, 1.0e-12);
  EXPECT_NEAR(result.relative_future_deck_xy_ned.y(), -1.955, 1.0e-12);
  EXPECT_NEAR(result.reference_xy_ned.x(), 11.09, 1.0e-12);
  EXPECT_NEAR(result.reference_xy_ned.y(), 18.045, 1.0e-12);
}

TEST(PredictionInformedReferenceTest, MissingPredictionFailsClosed)
{
  PredictionInformedReference adapter(PredictionInformedReferenceParameters{});
  auto input = valid_input();
  input.prediction.reset();

  const auto result = adapter.evaluate(input);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictionInformedReferenceRejectReason::kPredictionMissing));
}

TEST(PredictionInformedReferenceTest, StalePredictionFailsClosed)
{
  PredictionInformedReference adapter(PredictionInformedReferenceParameters{});
  auto input = valid_input();
  input.prediction->observation_age_s = 0.21;

  const auto result = adapter.evaluate(input);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictionInformedReferenceRejectReason::kPredictionStale));
}

TEST(PredictionInformedReferenceTest, InvalidUavPositionFailsClosed)
{
  PredictionInformedReference adapter(PredictionInformedReferenceParameters{});
  auto input = valid_input();
  input.uav_position_xy_ned.x() = std::numeric_limits<double>::quiet_NaN();

  const auto result = adapter.evaluate(input);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictionInformedReferenceRejectReason::kInvalidUavPosition));
}

TEST(PredictionInformedReferenceTest, CoverageShorterThanLookaheadFailsClosed)
{
  PredictionInformedReference adapter(PredictionInformedReferenceParameters{});
  auto input = valid_input();
  input.prediction->points.resize(9U);

  const auto result = adapter.evaluate(input);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(has_reason(
    result.reject_reasons,
    PredictionInformedReferenceRejectReason::kTrajectoryCoverageInsufficient));
}

TEST(PredictionInformedReferenceTest, RequestedSampleMustExistOnProductionGrid)
{
  PredictionInformedReference adapter(PredictionInformedReferenceParameters{});
  auto input = valid_input();
  input.prediction->points.erase(input.prediction->points.begin() + 9);

  const auto result = adapter.evaluate(input);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(has_reason(
    result.reject_reasons,
    PredictionInformedReferenceRejectReason::kRequestedSampleUnavailable));
}

TEST(PredictionInformedReferenceTest, InvalidTrajectoryTimeOrderingFailsClosed)
{
  PredictionInformedReference adapter(PredictionInformedReferenceParameters{});
  auto input = valid_input();
  input.prediction->points[4].relative_time_s = input.prediction->points[3].relative_time_s;

  const auto result = adapter.evaluate(input);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictionInformedReferenceRejectReason::kTrajectoryInvalid));
}

TEST(PredictionInformedReferenceTest, NonfinitePredictionPositionFailsClosed)
{
  PredictionInformedReference adapter(PredictionInformedReferenceParameters{});
  auto input = valid_input();
  input.prediction->points[9].position_ned_m.x() =
    std::numeric_limits<double>::infinity();

  const auto result = adapter.evaluate(input);
  EXPECT_FALSE(result.valid);
  EXPECT_TRUE(has_reason(
    result.reject_reasons, PredictionInformedReferenceRejectReason::kTrajectoryInvalid));
}

TEST(PredictionInformedReferenceTest, ConstructorRejectsLookaheadBeyondTrustedHorizon)
{
  auto parameters = PredictionInformedReferenceParameters{};
  parameters.lookahead_s = 0.60;
  EXPECT_THROW((void)PredictionInformedReference(parameters), std::invalid_argument);
}

TEST(PredictionInformedReferenceTest, ConstructorRejectsInvalidPredictionAgeLimit)
{
  auto parameters = PredictionInformedReferenceParameters{};
  parameters.max_prediction_age_s = -1.0;
  EXPECT_THROW((void)PredictionInformedReference(parameters), std::invalid_argument);
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
