// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "warmup_estimator.hpp"
#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp::observed_static_offline
{
namespace
{
Json observation(double time,bool available=true,double x=.01)
{
  return {{"time_s",time},{"available",available},{"relative_position_ned",{x,0.,5.}},
    {"body_position_ned",{0.,0.,-5.}},{"quaternion_wxyz",{0.,1.,0.,0.}}};
}
NativeExecutionState body()
{
  return {{0.,0.,-5.},Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity()};
}
TEST(ObservedWarmupEstimator, CurrentRawObservationFeedsOriginalApproach)
{
  WarmupEstimator estimator;estimator.observe(observation(1000.));
  const auto input=estimator.feedback(body(),1000.);
  ASSERT_TRUE(input.horizontal.tracking.estimated_state);
  EXPECT_DOUBLE_EQ(input.horizontal.tracking.estimated_state->position_ned.x(),.01);
  EXPECT_DOUBLE_EQ(input.horizontal.tracking.estimated_state->position_ned.z(),0.);
  EXPECT_TRUE(input.horizontal.tracking.visual_fresh);
  FrozenBaselineVerticalTask task(TrackingControlMode::kPredictedPositionVelocityFeedforward,true,false);
  EXPECT_TRUE(task.update(input).setpoint);
}
TEST(ObservedWarmupEstimator, MissingImageDoesNotRestampEstimateOrQuality)
{
  WarmupEstimator estimator;estimator.observe(observation(1000.));estimator.observe(observation(1000.05,false));
  const auto input=estimator.feedback(body(),1000.05);
  ASSERT_TRUE(input.horizontal.tracking.estimated_state);
  EXPECT_DOUBLE_EQ(input.horizontal.tracking.estimated_state->sample_time_s,1000.);
  EXPECT_FALSE(input.horizontal.tracking.visual_fresh);
  EXPECT_NEAR(input.horizontal.tracking.estimate_age_s,.05,1e-12);
  EXPECT_NEAR(input.estimator_state_age_s,.05,1e-12);
}
TEST(ObservedWarmupEstimator, RejectedOutlierCannotResetMeasurementAge)
{
  WarmupEstimator estimator;estimator.observe(observation(1000.));estimator.observe(observation(1000.05,true,100.));
  const auto input=estimator.feedback(body(),1000.05);
  EXPECT_FALSE(input.horizontal.tracking.visual_fresh);
  EXPECT_NEAR(input.horizontal.tracking.estimate_age_s,.05,1e-12);
  EXPECT_NEAR(input.estimator_state_age_s,0.,1e-12);
}
TEST(ObservedWarmupEstimator, LossUsesOriginalHalfSecondAndTwoSecondBoundaries)
{
  WarmupEstimator estimator;estimator.observe(observation(1000.));estimator.observe(observation(1000.5,false));
  EXPECT_TRUE(estimator.feedback(body(),1000.5).short_visual_loss);
  estimator.observe(observation(1002.,false));
  const auto input=estimator.feedback(body(),1002.);
  EXPECT_TRUE(estimator.long_loss(1002.));
  EXPECT_FALSE(input.horizontal.tracking.estimated_state);
  EXPECT_FALSE(input.horizontal.tracking.visual_fresh);
}
TEST(ObservedWarmupEstimator, ReacquisitionUsesOriginalEstimatorReinitialization)
{
  WarmupEstimator estimator;estimator.observe(observation(1000.));estimator.observe(observation(1002.1,true,.02));
  const auto input=estimator.feedback(body(),1002.1);
  ASSERT_TRUE(input.horizontal.tracking.estimated_state);
  EXPECT_DOUBLE_EQ(input.horizontal.tracking.estimated_state->sample_time_s,1002.1);
  EXPECT_DOUBLE_EQ(input.horizontal.tracking.estimated_state->position_ned.x(),.02);
  EXPECT_TRUE(input.horizontal.tracking.visual_fresh);
}
}
}
