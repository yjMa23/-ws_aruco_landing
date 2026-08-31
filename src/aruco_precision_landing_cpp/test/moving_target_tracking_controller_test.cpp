// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/moving_target_tracking_controller.hpp"

#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp
{
namespace
{

TargetStateEstimate make_estimate(
  const Eigen::Vector3d & position,
  const Eigen::Vector3d & velocity)
{
  TargetStateEstimate estimate;
  estimate.position_ned = position;
  estimate.velocity_ned = velocity;
  estimate.covariance.setIdentity();
  estimate.sample_time_s = 10.0;
  return estimate;
}

MovingTargetTrackingInput make_input()
{
  MovingTargetTrackingInput input;
  input.current_target_xy = Eigen::Vector2d::Zero();
  input.raw_visual_position_xy = Eigen::Vector2d{1.0, 2.0};
  input.estimated_state = make_estimate(
    Eigen::Vector3d{1.0, 2.0, 0.2},
    Eigen::Vector3d{0.4, -0.2, 0.0});
  input.predicted_position_xy = Eigen::Vector2d{1.2, 1.9};
  input.prediction_informed_position_xy = Eigen::Vector2d{1.6, 1.7};
  input.uav_position_xy = Eigen::Vector2d::Zero();
  input.uav_velocity_xy = Eigen::Vector2d::Zero();
  input.visual_fresh = true;
  input.estimate_age_s = 0.0;
  input.dt_s = 1.0;
  return input;
}

MovingTargetTrackingParameters permissive_parameters(TrackingControlMode mode)
{
  MovingTargetTrackingParameters parameters;
  parameters.mode = mode;
  parameters.max_position_target_speed_mps = 100.0;
  parameters.max_position_target_step_m = 100.0;
  parameters.velocity_feedforward_gain = 1.0;
  parameters.relative_velocity_gain = 0.0;
  parameters.max_velocity_feedforward_mps = 100.0;
  parameters.max_velocity_feedforward_acceleration_mps2 = 100.0;
  parameters.max_prediction_age_s = 1.0;
  return parameters;
}

TEST(MovingTargetTrackingControllerTest, ParsesAndNamesAllSupportedModes)
{
  const auto raw = tracking_control_mode_from_string("RAW_VISUAL_POSITION");
  const auto estimated = tracking_control_mode_from_string("ESTIMATED_POSITION");
  const auto estimated_ff =
    tracking_control_mode_from_string("ESTIMATED_POSITION_VELOCITY_FF");
  const auto predicted_ff =
    tracking_control_mode_from_string("PREDICTED_POSITION_VELOCITY_FF");
  const auto prediction_informed_ff =
    tracking_control_mode_from_string("PREDICTION_INFORMED_REFERENCE_FF");
  const auto relative_mpc = tracking_control_mode_from_string("RELATIVE_MPC");
  const auto relative_mpc_accel_only =
    tracking_control_mode_from_string("RELATIVE_MPC_ACCELERATION_ONLY_XY");
  const auto prediction_informed_mpc =
    tracking_control_mode_from_string("PREDICTION_INFORMED_REFERENCE_MPC");
  const auto gnss_visual_velocity =
    tracking_control_mode_from_string("GNSS_VISUAL_RELATIVE_VELOCITY");

  ASSERT_TRUE(raw.has_value());
  ASSERT_TRUE(estimated.has_value());
  ASSERT_TRUE(estimated_ff.has_value());
  ASSERT_TRUE(predicted_ff.has_value());
  ASSERT_TRUE(prediction_informed_ff.has_value());
  ASSERT_TRUE(relative_mpc.has_value());
  ASSERT_TRUE(relative_mpc_accel_only.has_value());
  ASSERT_TRUE(prediction_informed_mpc.has_value());
  ASSERT_TRUE(gnss_visual_velocity.has_value());
  EXPECT_STREQ(tracking_control_mode_name(*raw), "RAW_VISUAL_POSITION");
  EXPECT_STREQ(tracking_control_mode_name(*estimated), "ESTIMATED_POSITION");
  EXPECT_STREQ(
    tracking_control_mode_name(*estimated_ff),
    "ESTIMATED_POSITION_VELOCITY_FF");
  EXPECT_STREQ(
    tracking_control_mode_name(*predicted_ff),
    "PREDICTED_POSITION_VELOCITY_FF");
  EXPECT_STREQ(
    tracking_control_mode_name(*prediction_informed_ff),
    "PREDICTION_INFORMED_REFERENCE_FF");
  EXPECT_STREQ(tracking_control_mode_name(*relative_mpc), "RELATIVE_MPC");
  EXPECT_STREQ(
    tracking_control_mode_name(*relative_mpc_accel_only),
    "RELATIVE_MPC_ACCELERATION_ONLY_XY");
  EXPECT_STREQ(
    tracking_control_mode_name(*prediction_informed_mpc),
    "PREDICTION_INFORMED_REFERENCE_MPC");
  EXPECT_STREQ(
    tracking_control_mode_name(*gnss_visual_velocity),
    "GNSS_VISUAL_RELATIVE_VELOCITY");
  EXPECT_EQ(
    MovingTargetTrackingParameters{}.mode,
    TrackingControlMode::kPredictedPositionVelocityFeedforward);
  EXPECT_FALSE(tracking_control_mode_from_string("UNKNOWN").has_value());
}

TEST(MovingTargetTrackingControllerTest, GnssVisualVelocityModeUsesExternalDeckVelocityAndVisualPositionError)
{
  auto parameters = permissive_parameters(TrackingControlMode::kGnssVisualRelativeVelocity);
  parameters.gnss_visual_position_gain = 0.95;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.estimated_state = make_estimate(
    Eigen::Vector3d{0.20, -0.10, 0.0}, Eigen::Vector3d::Zero());
  input.external_deck_velocity_xy = Eigen::Vector2d{0.50, -0.20};
  input.uav_position_xy = Eigen::Vector2d{0.05, -0.05};

  const auto command = controller.compute(input);
  ASSERT_TRUE(command.has_value());
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(
    Eigen::Vector2d{0.6425, -0.2475}, 1.0e-9));
  EXPECT_FALSE(command->horizontal_position_setpoint_enabled);
  EXPECT_EQ(command->mode, TrackingControlMode::kGnssVisualRelativeVelocity);
}

TEST(MovingTargetTrackingControllerTest, GnssVisualVelocityModeRespectsVelocitySlewLimit)
{
  auto parameters = permissive_parameters(TrackingControlMode::kGnssVisualRelativeVelocity);
  parameters.gnss_visual_position_gain = 0.0;
  parameters.max_velocity_feedforward_acceleration_mps2 = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.dt_s = 0.05;
  input.external_deck_velocity_xy = Eigen::Vector2d{1.0, 0.0};

  const auto first = controller.compute(input);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(first->velocity_feedforward_xy.has_value());
  EXPECT_NEAR(first->velocity_feedforward_xy->x(), 0.05, 1.0e-9);
  EXPECT_NEAR(first->velocity_feedforward_xy->y(), 0.0, 1.0e-9);

  const auto second = controller.compute(input);
  ASSERT_TRUE(second.has_value());
  ASSERT_TRUE(second->velocity_feedforward_xy.has_value());
  EXPECT_NEAR(second->velocity_feedforward_xy->x(), 0.10, 1.0e-9);
}

TEST(MovingTargetTrackingControllerTest, GnssVisualVelocityModeFailsClosedWithoutFreshVisualOrGnssVelocity)
{
  MovingTargetTrackingController controller(
    permissive_parameters(TrackingControlMode::kGnssVisualRelativeVelocity));
  auto input = make_input();
  input.external_deck_velocity_xy = Eigen::Vector2d{0.5, 0.0};
  input.visual_fresh = false;
  EXPECT_FALSE(controller.compute(input).has_value());

  input.visual_fresh = true;
  input.external_deck_velocity_xy.reset();
  EXPECT_FALSE(controller.compute(input).has_value());
}

TEST(MovingTargetTrackingControllerTest, RawVisualModeUsesRawPositionWithoutFeedforward)
{
  MovingTargetTrackingController controller(
    permissive_parameters(TrackingControlMode::kRawVisualPosition));
  const auto command = controller.compute(make_input());

  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.0, 2.0}));
  EXPECT_FALSE(command->velocity_feedforward_xy.has_value());
  EXPECT_FALSE(command->used_prediction);
}

TEST(MovingTargetTrackingControllerTest, EstimatedPositionModeUsesFilteredPosition)
{
  MovingTargetTrackingController controller(
    permissive_parameters(TrackingControlMode::kEstimatedPosition));
  auto input = make_input();
  input.raw_visual_position_xy = Eigen::Vector2d{8.0, 9.0};

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.0, 2.0}));
  EXPECT_FALSE(command->velocity_feedforward_xy.has_value());
  EXPECT_FALSE(command->used_prediction);
}

TEST(MovingTargetTrackingControllerTest, PredictedModeUsesPredictionAndDeckVelocity)
{
  MovingTargetTrackingController controller(
    permissive_parameters(
      TrackingControlMode::kPredictedPositionVelocityFeedforward));
  const auto command = controller.compute(make_input());

  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.2, 1.9}));
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.4, -0.2}));
  EXPECT_TRUE(command->used_prediction);
  EXPECT_FALSE(command->used_short_loss_prediction);
}

TEST(MovingTargetTrackingControllerTest, PredictionInformedModeUsesFutureReferenceAndB0VelocityFeedback)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kPredictionInformedReferenceVelocityFeedforward);
  parameters.relative_velocity_gain = 0.5;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.uav_velocity_xy = Eigen::Vector2d{0.2, 0.0};

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.6, 1.7}));
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.5, -0.3}));
  EXPECT_TRUE(command->used_prediction);
  EXPECT_TRUE(command->used_prediction_informed_reference);
}

TEST(MovingTargetTrackingControllerTest, PredictionInformedModeFallsBackToB0Prediction)
{
  MovingTargetTrackingController controller(
    permissive_parameters(
      TrackingControlMode::kPredictionInformedReferenceVelocityFeedforward));
  auto input = make_input();
  input.prediction_informed_position_xy.reset();

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.2, 1.9}));
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.4, -0.2}));
  EXPECT_TRUE(command->used_prediction);
  EXPECT_FALSE(command->used_prediction_informed_reference);
}

TEST(MovingTargetTrackingControllerTest, PredictionInformedModeRejectsWhenBothReferencesMissing)
{
  MovingTargetTrackingController controller(
    permissive_parameters(
      TrackingControlMode::kPredictionInformedReferenceVelocityFeedforward));
  auto input = make_input();
  input.prediction_informed_position_xy.reset();
  input.predicted_position_xy.reset();
  EXPECT_FALSE(controller.compute(input).has_value());
}

TEST(MovingTargetTrackingControllerTest, RelativeMpcModeKeepsDeckVelocityFeedforward)
{
  MovingTargetTrackingController controller(
    permissive_parameters(TrackingControlMode::kRelativeMpc));
  const auto command = controller.compute(make_input());

  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->mode, TrackingControlMode::kRelativeMpc);
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.2, 1.9}));
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.4, -0.2}));
  EXPECT_TRUE(command->used_prediction);
}

TEST(MovingTargetTrackingControllerTest, PredictionInformedMpcUsesFutureReferenceWithPureDeckVelocityFeedforward)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kPredictionInformedReferenceMpc);
  parameters.relative_velocity_gain = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.uav_velocity_xy = Eigen::Vector2d{-1.0, 1.0};

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->mode, TrackingControlMode::kPredictionInformedReferenceMpc);
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.6, 1.7}));
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.4, -0.2}));
  ASSERT_TRUE(command->effective_relative_velocity_gain.has_value());
  EXPECT_DOUBLE_EQ(*command->effective_relative_velocity_gain, 0.0);
  EXPECT_TRUE(command->used_prediction_informed_reference);
}

TEST(MovingTargetTrackingControllerTest, PredictionInformedMpcFallsBackToB0ReferenceWithoutAddingRelativeVelocityFeedback)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kPredictionInformedReferenceMpc);
  parameters.relative_velocity_gain = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.prediction_informed_position_xy.reset();
  input.uav_velocity_xy = Eigen::Vector2d{-1.0, 1.0};

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.2, 1.9}));
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.4, -0.2}));
  EXPECT_FALSE(command->used_prediction_informed_reference);
  ASSERT_TRUE(command->effective_relative_velocity_gain.has_value());
  EXPECT_DOUBLE_EQ(*command->effective_relative_velocity_gain, 0.0);
}

TEST(MovingTargetTrackingControllerTest, RelativeMpcDoesNotDuplicateRelativeVelocityFeedback)
{
  auto parameters = permissive_parameters(TrackingControlMode::kRelativeMpc);
  parameters.relative_velocity_gain = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.uav_velocity_xy = Eigen::Vector2d{-1.0, 1.0};

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.4, -0.2}));
  ASSERT_TRUE(command->effective_relative_velocity_gain.has_value());
  EXPECT_DOUBLE_EQ(*command->effective_relative_velocity_gain, 0.0);
}

TEST(MovingTargetTrackingControllerTest, ParallelRuleBasedControllerProvidesFullFallbackFeedback)
{
  auto mpc_parameters = permissive_parameters(TrackingControlMode::kRelativeMpc);
  mpc_parameters.relative_velocity_gain = 1.0;
  auto rule_based_parameters = mpc_parameters;
  rule_based_parameters.mode = TrackingControlMode::kPredictedPositionVelocityFeedforward;
  MovingTargetTrackingController mpc_controller(mpc_parameters);
  MovingTargetTrackingController rule_based_controller(rule_based_parameters);
  auto input = make_input();
  input.uav_velocity_xy = Eigen::Vector2d{-1.0, 1.0};

  const auto mpc_command = mpc_controller.compute(input);
  const auto rule_based_command = rule_based_controller.compute(input);

  ASSERT_TRUE(mpc_command.has_value());
  ASSERT_TRUE(rule_based_command.has_value());
  ASSERT_TRUE(mpc_command->velocity_feedforward_xy.has_value());
  ASSERT_TRUE(rule_based_command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(mpc_command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.4, -0.2}));
  EXPECT_TRUE(rule_based_command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{1.8, -1.4}));
  ASSERT_TRUE(rule_based_command->effective_relative_velocity_gain.has_value());
  EXPECT_DOUBLE_EQ(*rule_based_command->effective_relative_velocity_gain, 1.0);
}

TEST(MovingTargetTrackingControllerTest, RelativeVelocityGainDampsUavVelocityError)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.relative_velocity_gain = 0.5;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(),
    Eigen::Vector3d{1.0, 0.0, 0.0});
  input.uav_velocity_xy = Eigen::Vector2d{0.2, 0.0};

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{1.4, 0.0}));
  ASSERT_TRUE(command->effective_relative_velocity_gain.has_value());
  EXPECT_DOUBLE_EQ(*command->effective_relative_velocity_gain, 0.5);
  EXPECT_FALSE(command->estimated_deck_acceleration_xy.has_value());
}

TEST(MovingTargetTrackingControllerTest, AdaptiveGainUsesMinimumOnFirstEstimate)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.relative_velocity_gain = 0.25;
  parameters.adaptive_relative_velocity_gain_enabled = true;
  parameters.adaptive_relative_velocity_gain_parameters.min_gain = 0.25;
  parameters.adaptive_relative_velocity_gain_parameters.max_gain = 1.0;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_low_threshold_mps2 = 0.10;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_high_threshold_mps2 = 0.50;
  parameters.adaptive_relative_velocity_gain_parameters.max_acceleration_mps2 = 1.0;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_filter_gain = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(), Eigen::Vector3d{1.0, 0.0, 0.0});
  input.uav_velocity_xy = Eigen::Vector2d::Zero();

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  ASSERT_TRUE(command->effective_relative_velocity_gain.has_value());
  ASSERT_TRUE(command->estimated_deck_acceleration_xy.has_value());
  EXPECT_DOUBLE_EQ(*command->effective_relative_velocity_gain, 0.25);
  EXPECT_TRUE(command->estimated_deck_acceleration_xy->isZero(1.0e-12));
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{1.25, 0.0}));
}

TEST(MovingTargetTrackingControllerTest, AdaptiveGainRisesOnNewAcceleratingEstimate)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.adaptive_relative_velocity_gain_enabled = true;
  parameters.adaptive_relative_velocity_gain_parameters.min_gain = 0.25;
  parameters.adaptive_relative_velocity_gain_parameters.max_gain = 1.0;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_low_threshold_mps2 = 0.10;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_high_threshold_mps2 = 0.50;
  parameters.adaptive_relative_velocity_gain_parameters.max_acceleration_mps2 = 1.0;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_filter_gain = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(), Eigen::Vector3d{0.0, 0.0, 0.0});
  input.uav_velocity_xy = Eigen::Vector2d::Zero();
  ASSERT_TRUE(controller.compute(input).has_value());

  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(), Eigen::Vector3d{0.6, 0.0, 0.0});
  input.estimated_state->sample_time_s = 11.0;
  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  ASSERT_TRUE(command->effective_relative_velocity_gain.has_value());
  ASSERT_TRUE(command->estimated_deck_acceleration_xy.has_value());
  EXPECT_DOUBLE_EQ(*command->effective_relative_velocity_gain, 1.0);
  EXPECT_TRUE(command->estimated_deck_acceleration_xy->isApprox(Eigen::Vector2d{0.6, 0.0}));
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{1.2, 0.0}));
}

TEST(MovingTargetTrackingControllerTest, RepeatedEstimateKeepsLastAdaptiveGain)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.adaptive_relative_velocity_gain_enabled = true;
  parameters.adaptive_relative_velocity_gain_parameters.min_gain = 0.25;
  parameters.adaptive_relative_velocity_gain_parameters.max_gain = 1.0;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_low_threshold_mps2 = 0.10;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_high_threshold_mps2 = 0.50;
  parameters.adaptive_relative_velocity_gain_parameters.max_acceleration_mps2 = 1.0;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_filter_gain = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  ASSERT_TRUE(controller.compute(input).has_value());
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(), Eigen::Vector3d{0.6, 0.0, 0.0});
  input.estimated_state->sample_time_s = 11.0;
  const auto accelerated = controller.compute(input);
  const auto repeated = controller.compute(input);

  ASSERT_TRUE(accelerated.has_value());
  ASSERT_TRUE(repeated.has_value());
  ASSERT_TRUE(repeated->effective_relative_velocity_gain.has_value());
  ASSERT_TRUE(repeated->estimated_deck_acceleration_xy.has_value());
  EXPECT_DOUBLE_EQ(*repeated->effective_relative_velocity_gain, 1.0);
  EXPECT_TRUE(repeated->estimated_deck_acceleration_xy->isApprox(Eigen::Vector2d{0.6, 0.0}));
}

TEST(MovingTargetTrackingControllerTest, AdaptiveGainPersistsDuringShortLossAndResetClearsIt)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.adaptive_relative_velocity_gain_enabled = true;
  parameters.adaptive_relative_velocity_gain_parameters.min_gain = 0.25;
  parameters.adaptive_relative_velocity_gain_parameters.max_gain = 1.0;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_low_threshold_mps2 = 0.10;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_high_threshold_mps2 = 0.50;
  parameters.adaptive_relative_velocity_gain_parameters.max_acceleration_mps2 = 1.0;
  parameters.adaptive_relative_velocity_gain_parameters.acceleration_filter_gain = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  ASSERT_TRUE(controller.compute(input).has_value());
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(), Eigen::Vector3d{0.6, 0.0, 0.0});
  input.estimated_state->sample_time_s = 11.0;
  ASSERT_TRUE(controller.compute(input).has_value());

  input.visual_fresh = false;
  input.estimate_age_s = 0.5;
  const auto short_loss = controller.compute(input);
  ASSERT_TRUE(short_loss.has_value());
  ASSERT_TRUE(short_loss->effective_relative_velocity_gain.has_value());
  EXPECT_DOUBLE_EQ(*short_loss->effective_relative_velocity_gain, 1.0);

  controller.reset();
  input.visual_fresh = true;
  input.estimate_age_s = 0.0;
  const auto after_reset = controller.compute(input);
  ASSERT_TRUE(after_reset.has_value());
  ASSERT_TRUE(after_reset->effective_relative_velocity_gain.has_value());
  EXPECT_DOUBLE_EQ(*after_reset->effective_relative_velocity_gain, 0.25);
}

TEST(MovingTargetTrackingControllerTest, LimitsPositionBySpeedAndPerCycleStep)
{
  auto parameters = permissive_parameters(TrackingControlMode::kRawVisualPosition);
  parameters.max_position_target_speed_mps = 1.0;
  parameters.max_position_target_step_m = 0.20;
  MovingTargetTrackingController controller(parameters);

  auto input = make_input();
  input.raw_visual_position_xy = Eigen::Vector2d{10.0, 0.0};
  input.dt_s = 1.0;
  const auto step_limited = controller.compute(input);
  ASSERT_TRUE(step_limited.has_value());
  EXPECT_TRUE(step_limited->position_target_xy.isApprox(Eigen::Vector2d{0.20, 0.0}));

  input.current_target_xy.setZero();
  input.dt_s = 0.10;
  const auto speed_limited = controller.compute(input);
  ASSERT_TRUE(speed_limited.has_value());
  EXPECT_TRUE(speed_limited->position_target_xy.isApprox(Eigen::Vector2d{0.10, 0.0}));
}

TEST(MovingTargetTrackingControllerTest, LimitsVelocityMagnitude)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.max_velocity_feedforward_mps = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(),
    Eigen::Vector3d{3.0, 4.0, 0.0});

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_NEAR(command->velocity_feedforward_xy->norm(), 1.0, 1.0e-12);
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.6, 0.8}));
}

TEST(MovingTargetTrackingControllerTest, LimitsVelocityAccelerationFromZeroAndHistory)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.max_velocity_feedforward_acceleration_mps2 = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.dt_s = 0.10;
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(),
    Eigen::Vector3d{1.0, 0.0, 0.0});

  const auto first = controller.compute(input);
  const auto second = controller.compute(input);

  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  ASSERT_TRUE(first->velocity_feedforward_xy.has_value());
  ASSERT_TRUE(second->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(first->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.10, 0.0}));
  EXPECT_TRUE(second->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.20, 0.0}));
}

TEST(MovingTargetTrackingControllerTest, ShortLossUsesPredictionAndDecaysFeedforward)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kPredictedPositionVelocityFeedforward);
  parameters.max_prediction_age_s = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.visual_fresh = false;
  input.estimate_age_s = 0.50;
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(),
    Eigen::Vector3d{1.0, 0.0, 0.0});

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  ASSERT_TRUE(command->velocity_feedforward_xy.has_value());
  EXPECT_TRUE(command->velocity_feedforward_xy->isApprox(Eigen::Vector2d{0.50, 0.0}));
  EXPECT_TRUE(command->used_prediction);
  EXPECT_TRUE(command->used_short_loss_prediction);
}

TEST(MovingTargetTrackingControllerTest, RejectsPredictionAfterMaximumAge)
{
  MovingTargetTrackingController controller(
    permissive_parameters(
      TrackingControlMode::kPredictedPositionVelocityFeedforward));
  auto input = make_input();
  input.visual_fresh = false;
  input.estimate_age_s = 1.01;

  EXPECT_FALSE(controller.compute(input).has_value());
}

TEST(MovingTargetTrackingControllerTest, FreshVisualDoesNotBypassStaleEstimateAge)
{
  MovingTargetTrackingController controller(
    permissive_parameters(
      TrackingControlMode::kPredictedPositionVelocityFeedforward));
  auto input = make_input();
  input.visual_fresh = true;
  input.estimate_age_s = 1.01;

  EXPECT_FALSE(controller.compute(input).has_value());
}

TEST(MovingTargetTrackingControllerTest, RawVisualModeDoesNotRequireEstimatorAge)
{
  MovingTargetTrackingController controller(
    permissive_parameters(TrackingControlMode::kRawVisualPosition));
  auto input = make_input();
  input.estimated_state.reset();
  input.predicted_position_xy.reset();
  input.estimate_age_s = std::numeric_limits<double>::infinity();

  const auto command = controller.compute(input);

  ASSERT_TRUE(command.has_value());
  EXPECT_TRUE(command->position_target_xy.isApprox(Eigen::Vector2d{1.0, 2.0}));
  EXPECT_FALSE(command->velocity_feedforward_xy.has_value());
}

TEST(MovingTargetTrackingControllerTest, RequiresUavVelocityForRelativeVelocityFeedback)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.relative_velocity_gain = 0.25;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.uav_velocity_xy.reset();

  EXPECT_FALSE(controller.compute(input).has_value());
}

TEST(MovingTargetTrackingControllerTest, ResetClearsVelocityAccelerationHistory)
{
  auto parameters = permissive_parameters(
    TrackingControlMode::kEstimatedPositionVelocityFeedforward);
  parameters.max_velocity_feedforward_acceleration_mps2 = 1.0;
  MovingTargetTrackingController controller(parameters);
  auto input = make_input();
  input.dt_s = 0.10;
  input.estimated_state = make_estimate(
    Eigen::Vector3d::Zero(),
    Eigen::Vector3d{1.0, 0.0, 0.0});

  ASSERT_TRUE(controller.compute(input).has_value());
  const auto second = controller.compute(input);
  ASSERT_TRUE(second.has_value());
  ASSERT_TRUE(second->velocity_feedforward_xy.has_value());
  EXPECT_NEAR(second->velocity_feedforward_xy->x(), 0.20, 1.0e-12);

  controller.reset();
  const auto after_reset = controller.compute(input);
  ASSERT_TRUE(after_reset.has_value());
  ASSERT_TRUE(after_reset->velocity_feedforward_xy.has_value());
  EXPECT_NEAR(after_reset->velocity_feedforward_xy->x(), 0.10, 1.0e-12);
}

TEST(MovingTargetTrackingControllerTest, RejectsInvalidParametersAndInputs)
{
  auto invalid_parameters = permissive_parameters(TrackingControlMode::kRawVisualPosition);
  invalid_parameters.max_prediction_age_s = 0.0;
  EXPECT_THROW(
    MovingTargetTrackingController invalid_controller(invalid_parameters),
    std::invalid_argument);

  invalid_parameters = permissive_parameters(TrackingControlMode::kRawVisualPosition);
  invalid_parameters.relative_velocity_gain = -0.1;
  EXPECT_THROW(
    MovingTargetTrackingController invalid_controller(invalid_parameters),
    std::invalid_argument);

  invalid_parameters = permissive_parameters(TrackingControlMode::kRawVisualPosition);
  invalid_parameters.adaptive_relative_velocity_gain_parameters.max_gain = -1.0;
  EXPECT_THROW(
    MovingTargetTrackingController invalid_controller(invalid_parameters),
    std::invalid_argument);

  MovingTargetTrackingController controller(
    permissive_parameters(TrackingControlMode::kRawVisualPosition));
  auto input = make_input();
  input.dt_s = 0.0;
  EXPECT_FALSE(controller.compute(input).has_value());

  input = make_input();
  input.current_target_xy.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(controller.compute(input).has_value());

  input = make_input();
  input.raw_visual_position_xy.reset();
  EXPECT_FALSE(controller.compute(input).has_value());
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
