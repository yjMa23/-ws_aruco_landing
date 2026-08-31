// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/relative_mpc_controller.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp
{
namespace
{

RelativeMpcParameters test_parameters()
{
  RelativeMpcParameters parameters;
  parameters.sample_period_s = 0.05;
  parameters.horizon_steps = 8;
  parameters.state_weights = Eigen::Vector4d{10.0, 10.0, 3.0, 3.0};
  parameters.terminal_state_weights = Eigen::Vector4d{20.0, 20.0, 6.0, 6.0};
  parameters.control_weights = Eigen::Vector2d{0.1, 0.1};
  parameters.control_increment_weights = Eigen::Vector2d{0.5, 0.5};
  parameters.speed_slack_weight = 1000.0;
  parameters.maximum_uav_speed_mps = 2.0;
  parameters.maximum_acceleration_mps2 = 1.5;
  parameters.maximum_acceleration_increment_mps2 = 0.4;
  parameters.maximum_speed_slack_mps = 2.0;
  parameters.maximum_iterations = 2000;
  parameters.absolute_tolerance = 1.0e-5;
  parameters.relative_tolerance = 1.0e-5;
  parameters.time_limit_s = 0.05;
  parameters.warm_start_enabled = true;
  parameters.active_constraint_tolerance = 2.0e-3;
  return parameters;
}

RelativeMpcInput zero_input()
{
  RelativeMpcInput input;
  input.relative_state.setZero();
  input.deck_velocity_xy.setZero();
  input.previous_control_xy.setZero();
  input.dt_s = 0.05;
  return input;
}

RelativeMpcResult initialize_and_solve(
  RelativeMpcController & controller,
  const RelativeMpcInput & input)
{
  EXPECT_TRUE(controller.initialize());
  EXPECT_TRUE(controller.initialized());
  return controller.solve(input);
}

TEST(RelativeMpcControllerTest, AccelerationFeedforwardIsDisabledForFailureAndContact)
{
  EXPECT_TRUE(RelativeMpcController::acceleration_feedforward_allowed(true, false));
  EXPECT_FALSE(RelativeMpcController::acceleration_feedforward_allowed(false, false));
  EXPECT_FALSE(RelativeMpcController::acceleration_feedforward_allowed(true, true));
  EXPECT_FALSE(RelativeMpcController::acceleration_feedforward_allowed(false, true));
  EXPECT_STREQ(
    relative_mpc_status_name(RelativeMpcStatus::kTerminalPhaseDisengaged),
    "TERMINAL_RULE_BASED_TRACKING");
}

TEST(RelativeMpcControllerTest, ContinuousModelHasRequiredSignsAndDimensions)
{
  const auto model = RelativeMpcController::continuous_model();
  Eigen::Matrix4d expected_a = Eigen::Matrix4d::Zero();
  expected_a.block<2, 2>(0, 2).setIdentity();
  Eigen::Matrix<double, 4, 2> expected_b = Eigen::Matrix<double, 4, 2>::Zero();
  expected_b.block<2, 2>(2, 0) = -Eigen::Matrix2d::Identity();
  Eigen::Matrix<double, 4, 2> expected_e = Eigen::Matrix<double, 4, 2>::Zero();
  expected_e.block<2, 2>(2, 0).setIdentity();

  EXPECT_EQ(model.a.rows(), 4);
  EXPECT_EQ(model.a.cols(), 4);
  EXPECT_EQ(model.b.rows(), 4);
  EXPECT_EQ(model.b.cols(), 2);
  EXPECT_EQ(model.e.rows(), 4);
  EXPECT_EQ(model.e.cols(), 2);
  EXPECT_TRUE(model.a.isApprox(expected_a));
  EXPECT_TRUE(model.b.isApprox(expected_b));
  EXPECT_TRUE(model.e.isApprox(expected_e));
}

TEST(RelativeMpcControllerTest, DiscreteModelMatchesExactZeroOrderHold)
{
  constexpr double sample_period_s = 0.2;
  const auto model = RelativeMpcController::discrete_model(sample_period_s);
  Eigen::Matrix4d expected_a = Eigen::Matrix4d::Identity();
  expected_a.block<2, 2>(0, 2) = sample_period_s * Eigen::Matrix2d::Identity();
  Eigen::Matrix<double, 4, 2> expected_b = Eigen::Matrix<double, 4, 2>::Zero();
  expected_b.block<2, 2>(0, 0) = -0.5 * sample_period_s * sample_period_s *
    Eigen::Matrix2d::Identity();
  expected_b.block<2, 2>(2, 0) = -sample_period_s * Eigen::Matrix2d::Identity();
  Eigen::Matrix<double, 4, 2> expected_e = Eigen::Matrix<double, 4, 2>::Zero();
  expected_e.block<2, 2>(0, 0) = 0.5 * sample_period_s * sample_period_s *
    Eigen::Matrix2d::Identity();
  expected_e.block<2, 2>(2, 0) = sample_period_s * Eigen::Matrix2d::Identity();

  EXPECT_TRUE(model.a.isApprox(expected_a));
  EXPECT_TRUE(model.b.isApprox(expected_b));
  EXPECT_TRUE(model.e.isApprox(expected_e));
  EXPECT_THROW(RelativeMpcController::discrete_model(0.0), std::invalid_argument);
  EXPECT_THROW(
    RelativeMpcController::discrete_model(std::numeric_limits<double>::infinity()),
    std::invalid_argument);
}

TEST(RelativeMpcControllerTest, QpDimensionsAndMatricesAreConsistent)
{
  const auto parameters = test_parameters();
  RelativeMpcController controller(parameters);
  const std::size_t horizon = static_cast<std::size_t>(parameters.horizon_steps);

  EXPECT_EQ(controller.variable_count(), 8U * horizon + 6U);
  EXPECT_EQ(controller.constraint_count(), 14U * horizon + 10U);
  EXPECT_EQ(controller.hessian().rows(), static_cast<Eigen::Index>(controller.variable_count()));
  EXPECT_EQ(controller.hessian().cols(), static_cast<Eigen::Index>(controller.variable_count()));
  EXPECT_EQ(
    controller.constraint_matrix().rows(),
    static_cast<Eigen::Index>(controller.constraint_count()));
  EXPECT_EQ(
    controller.constraint_matrix().cols(),
    static_cast<Eigen::Index>(controller.variable_count()));
  EXPECT_TRUE(
    Eigen::MatrixXd(controller.hessian()).isApprox(
      Eigen::MatrixXd(controller.hessian().transpose()), 1.0e-12));
  EXPECT_GT(controller.hessian().nonZeros(), 0);
  EXPECT_GT(controller.constraint_matrix().nonZeros(), 0);
}

TEST(RelativeMpcControllerTest, RelativeSpeedEnvelopeAddsOnlyExplicitlyEnabledDimensions)
{
  const auto baseline_parameters = test_parameters();
  RelativeMpcController baseline(baseline_parameters);
  const std::size_t horizon = static_cast<std::size_t>(baseline_parameters.horizon_steps);
  EXPECT_EQ(baseline.variable_count(), 8U * horizon + 6U);
  EXPECT_EQ(baseline.constraint_count(), 14U * horizon + 10U);

  auto envelope_parameters = baseline_parameters;
  envelope_parameters.relative_speed_envelope_enabled = true;
  RelativeMpcController envelope(envelope_parameters);
  EXPECT_EQ(envelope.variable_count(), baseline.variable_count() + horizon + 1U);
  EXPECT_EQ(
    envelope.constraint_count(),
    baseline.constraint_count() + 17U * (horizon + 1U));
}

TEST(RelativeMpcControllerTest, RelativeSpeedEnvelopeSolutionSatisfiesPolygonWithSlack)
{
  auto parameters = test_parameters();
  parameters.relative_speed_envelope_enabled = true;
  parameters.relative_speed_envelope_maximum_mps = 0.15;
  parameters.relative_speed_envelope_slack_weight = 1000.0;
  parameters.relative_speed_envelope_maximum_slack_mps = 2.0;
  parameters.maximum_acceleration_increment_mps2 = 1.5;
  parameters.maximum_iterations = 1000;
  parameters.absolute_tolerance = 1.0e-4;
  parameters.relative_tolerance = 1.0e-4;
  parameters.time_limit_s = 0.02;
  RelativeMpcController controller(parameters);
  auto input = zero_input();
  input.relative_state.tail<2>() = Eigen::Vector2d{0.25, -0.05};
  const auto result = initialize_and_solve(controller, input);

  ASSERT_TRUE(result.success) << result.solver_status;
  ASSERT_EQ(result.relative_speed_envelope_slacks.size(), result.predicted_states.size());
  constexpr double pi = 3.14159265358979323846;
  constexpr std::size_t sides = 16U;
  const double radius = parameters.relative_speed_envelope_maximum_mps *
    std::cos(pi / static_cast<double>(sides));
  for (std::size_t step = 0; step < result.predicted_states.size(); ++step) {
    const Eigen::Vector2d velocity = result.predicted_states[step].tail<2>();
    const double slack = result.relative_speed_envelope_slacks[step];
    EXPECT_GE(slack, -3.0e-3);
    EXPECT_LE(slack, parameters.relative_speed_envelope_maximum_slack_mps + 3.0e-3);
    for (std::size_t side = 0; side < sides; ++side) {
      const double angle = 2.0 * pi * static_cast<double>(side) /
        static_cast<double>(sides);
      const Eigen::Vector2d normal{std::cos(angle), std::sin(angle)};
      EXPECT_LE(normal.dot(velocity), radius + slack + 3.0e-3);
    }
  }
  EXPECT_GT(result.relative_speed_envelope_slacks.front(), 0.08);
}

TEST(RelativeMpcControllerTest, RelativeSpeedEnvelopeDisabledKeepsHistoricalSolveAndNoSlack)
{
  auto parameters = test_parameters();
  parameters.relative_speed_envelope_enabled = false;
  RelativeMpcController controller(parameters);
  auto input = zero_input();
  input.relative_state = Eigen::Vector4d{0.3, -0.2, 0.4, -0.1};
  const auto result = initialize_and_solve(controller, input);
  ASSERT_TRUE(result.success) << result.solver_status;
  EXPECT_TRUE(result.relative_speed_envelope_slacks.empty());
}

TEST(RelativeMpcControllerTest, ZeroErrorProducesFiniteNearZeroControl)
{
  RelativeMpcController controller(test_parameters());
  const auto result = initialize_and_solve(controller, zero_input());

  ASSERT_TRUE(result.success) << result.solver_status;
  EXPECT_FALSE(result.fallback_required);
  EXPECT_TRUE(result.solver_called);
  EXPECT_EQ(result.status, RelativeMpcStatus::kSolved);
  EXPECT_TRUE(result.first_control_xy.allFinite());
  EXPECT_NEAR(result.first_control_xy.norm(), 0.0, 1.0e-5);
  EXPECT_EQ(result.predicted_states.size(), 9U);
  EXPECT_EQ(result.predicted_controls.size(), 8U);
  EXPECT_GE(result.iteration_count, 1);
  EXPECT_GE(result.solve_time_ms, 0.0);
  EXPECT_TRUE(std::isfinite(result.objective));
}

TEST(RelativeMpcControllerTest, PositiveAndNegativePositionErrorsCommandCorrectDirection)
{
  RelativeMpcController positive_controller(test_parameters());
  auto positive_input = zero_input();
  positive_input.relative_state.x() = 1.0;
  const auto positive = initialize_and_solve(positive_controller, positive_input);
  ASSERT_TRUE(positive.success) << positive.solver_status;
  EXPECT_GT(positive.first_control_xy.x(), 0.0);
  EXPECT_NEAR(positive.first_control_xy.y(), 0.0, 1.0e-5);

  RelativeMpcController negative_controller(test_parameters());
  auto negative_input = zero_input();
  negative_input.relative_state.x() = -1.0;
  const auto negative = initialize_and_solve(negative_controller, negative_input);
  ASSERT_TRUE(negative.success) << negative.solver_status;
  EXPECT_LT(negative.first_control_xy.x(), 0.0);
  EXPECT_NEAR(negative.first_control_xy.y(), 0.0, 1.0e-5);
}

TEST(RelativeMpcControllerTest, NonzeroRelativePositionReferenceChangesObjectiveWithoutChangingDefault)
{
  RelativeMpcController default_controller(test_parameters());
  auto default_input = zero_input();
  const auto baseline = initialize_and_solve(default_controller, default_input);
  ASSERT_TRUE(baseline.success) << baseline.solver_status;
  EXPECT_TRUE(baseline.relative_position_reference_xy.isApprox(Eigen::Vector2d::Zero()));

  RelativeMpcController aligned_controller(test_parameters());
  auto aligned_input = default_input;
  aligned_input.relative_position_reference_xy = Eigen::Vector2d{-0.2, 0.0};
  const auto aligned = initialize_and_solve(aligned_controller, aligned_input);
  ASSERT_TRUE(aligned.success) << aligned.solver_status;
  EXPECT_TRUE(
    aligned.relative_position_reference_xy.isApprox(Eigen::Vector2d{-0.2, 0.0}));
  EXPECT_NEAR(baseline.first_control_xy.x(), 0.0, 1.0e-5);
  EXPECT_GT(aligned.first_control_xy.x(), 0.0);
}

TEST(RelativeMpcControllerTest, ReferenceAheadOfCurrentDeckCommandsTowardFutureReference)
{
  RelativeMpcController controller(test_parameters());
  auto input = zero_input();
  // e = p_deck - p_uav. A future target ahead of the current deck corresponds to
  // a negative desired relative error. Positive UAV acceleration drives e negative.
  input.relative_position_reference_xy = Eigen::Vector2d{-0.5, 0.0};
  const auto result = initialize_and_solve(controller, input);
  ASSERT_TRUE(result.success) << result.solver_status;
  EXPECT_GT(result.first_control_xy.x(), 0.0);
  EXPECT_NEAR(result.first_control_xy.y(), 0.0, 1.0e-5);
}

TEST(RelativeMpcControllerTest, TimeVaryingRelativePositionReferenceChangesOnlyExplicitObjective)
{
  const auto parameters = test_parameters();
  RelativeMpcController baseline_controller(parameters);
  const auto baseline = initialize_and_solve(baseline_controller, zero_input());
  ASSERT_TRUE(baseline.success) << baseline.solver_status;
  EXPECT_TRUE(baseline.relative_position_reference_trajectory_xy.empty());

  RelativeMpcController trajectory_controller(parameters);
  auto input = zero_input();
  std::vector<Eigen::Vector2d> references(
    static_cast<std::size_t>(parameters.horizon_steps + 1), Eigen::Vector2d::Zero());
  for (std::size_t step = 1; step < references.size(); ++step) {
    references[step] = Eigen::Vector2d{-0.20, 0.0};
  }
  input.relative_position_reference_trajectory_xy = references;
  const auto candidate = initialize_and_solve(trajectory_controller, input);
  ASSERT_TRUE(candidate.success) << candidate.solver_status;
  ASSERT_EQ(candidate.relative_position_reference_trajectory_xy.size(), references.size());
  EXPECT_GT(candidate.first_control_xy.x(), baseline.first_control_xy.x() + 1.0e-4);
  EXPECT_NEAR(candidate.first_control_xy.y(), 0.0, 1.0e-5);
}

TEST(RelativeMpcControllerTest, RejectsInvalidRelativePositionReferenceTrajectory)
{
  const auto parameters = test_parameters();
  RelativeMpcController controller(parameters);
  ASSERT_TRUE(controller.initialize());

  auto wrong_size = zero_input();
  wrong_size.relative_position_reference_trajectory_xy =
    std::vector<Eigen::Vector2d>(3U, Eigen::Vector2d::Zero());
  EXPECT_EQ(controller.solve(wrong_size).status, RelativeMpcStatus::kInvalidInput);

  auto ambiguous = zero_input();
  ambiguous.relative_position_reference_xy = Eigen::Vector2d::Zero();
  ambiguous.relative_position_reference_trajectory_xy = std::vector<Eigen::Vector2d>(
    static_cast<std::size_t>(parameters.horizon_steps + 1), Eigen::Vector2d::Zero());
  EXPECT_EQ(controller.solve(ambiguous).status, RelativeMpcStatus::kInvalidInput);

  auto nonfinite = zero_input();
  auto references = std::vector<Eigen::Vector2d>(
    static_cast<std::size_t>(parameters.horizon_steps + 1), Eigen::Vector2d::Zero());
  references[2].x() = std::numeric_limits<double>::quiet_NaN();
  nonfinite.relative_position_reference_trajectory_xy = references;
  EXPECT_EQ(controller.solve(nonfinite).status, RelativeMpcStatus::kInvalidInput);
}

TEST(RelativeMpcControllerTest, RejectsNonfiniteRelativePositionReference)
{
  RelativeMpcController controller(test_parameters());
  ASSERT_TRUE(controller.initialize());
  auto input = zero_input();
  input.relative_position_reference_xy = Eigen::Vector2d{
    std::numeric_limits<double>::quiet_NaN(), 0.0};
  const auto result = controller.solve(input);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.status, RelativeMpcStatus::kInvalidInput);
}

TEST(RelativeMpcControllerTest, RelativeVelocityIsDampedInBothDirections)
{
  RelativeMpcController positive_controller(test_parameters());
  auto positive_input = zero_input();
  positive_input.relative_state.z() = 0.8;
  const auto positive = initialize_and_solve(positive_controller, positive_input);
  ASSERT_TRUE(positive.success) << positive.solver_status;
  EXPECT_GT(positive.first_control_xy.x(), 0.0);

  RelativeMpcController negative_controller(test_parameters());
  auto negative_input = zero_input();
  negative_input.relative_state.z() = -0.8;
  const auto negative = initialize_and_solve(negative_controller, negative_input);
  ASSERT_TRUE(negative.success) << negative.solver_status;
  EXPECT_LT(negative.first_control_xy.x(), 0.0);
}

TEST(RelativeMpcControllerTest, DeckAccelerationDisturbanceProducesMatchingControlDirection)
{
  RelativeMpcController controller(test_parameters());
  auto input = zero_input();
  input.deck_acceleration_xy = Eigen::Vector2d{0.5, -0.3};
  const auto result = initialize_and_solve(controller, input);

  ASSERT_TRUE(result.success) << result.solver_status;
  EXPECT_TRUE(result.deck_acceleration_valid);
  EXPECT_TRUE(result.deck_acceleration_used_xy.isApprox(Eigen::Vector2d{0.5, -0.3}));
  EXPECT_GT(result.first_control_xy.x(), 0.0);
  EXPECT_LT(result.first_control_xy.y(), 0.0);
}

TEST(RelativeMpcControllerTest, DeckAccelerationDisturbanceScaleOnlyChangesUsedDisturbance)
{
  auto baseline_parameters = test_parameters();
  auto scaled_parameters = baseline_parameters;
  scaled_parameters.deck_acceleration_disturbance_scale = 0.7;
  RelativeMpcController baseline_controller(baseline_parameters);
  RelativeMpcController scaled_controller(scaled_parameters);
  auto input = zero_input();
  input.deck_acceleration_xy = Eigen::Vector2d{0.5, -0.3};

  const auto baseline = initialize_and_solve(baseline_controller, input);
  const auto scaled = initialize_and_solve(scaled_controller, input);
  ASSERT_TRUE(baseline.success) << baseline.solver_status;
  ASSERT_TRUE(scaled.success) << scaled.solver_status;
  EXPECT_TRUE(baseline.deck_acceleration_used_xy.isApprox(Eigen::Vector2d{0.5, -0.3}));
  EXPECT_TRUE(scaled.deck_acceleration_used_xy.isApprox(Eigen::Vector2d{0.35, -0.21}));
  EXPECT_GT(baseline.first_control_xy.x(), 0.0);
  EXPECT_LT(baseline.first_control_xy.y(), 0.0);
  EXPECT_GT(scaled.first_control_xy.x(), 0.0);
  EXPECT_LT(scaled.first_control_xy.y(), 0.0);
  EXPECT_LT(scaled.first_control_xy.norm(), baseline.first_control_xy.norm());

  const auto model = RelativeMpcController::discrete_model(scaled_parameters.sample_period_s);
  for (std::size_t step = 0; step < scaled.predicted_controls.size(); ++step) {
    const Eigen::Vector4d expected =
      model.a * scaled.predicted_states[step] +
      model.b * scaled.predicted_controls[step] +
      model.e * (0.7 * *input.deck_acceleration_xy);
    EXPECT_TRUE(scaled.predicted_states[step + 1U].isApprox(expected, 3.0e-4));
  }
}

TEST(RelativeMpcControllerTest, AccelerationConstraintIsNeverExceeded)
{
  auto parameters = test_parameters();
  parameters.maximum_acceleration_mps2 = 0.3;
  parameters.maximum_acceleration_increment_mps2 = 1.0;
  RelativeMpcController controller(parameters);
  auto input = zero_input();
  input.relative_state.x() = 100.0;
  const auto result = initialize_and_solve(controller, input);

  ASSERT_TRUE(result.success) << result.solver_status;
  EXPECT_LE(std::abs(result.first_control_xy.x()), 0.3 + 1.0e-6);
  for (const auto & control : result.predicted_controls) {
    EXPECT_LE(control.cwiseAbs().maxCoeff(), 0.3 + 2.0e-3);
  }
  EXPECT_GT(result.active_constraints, 0U);
}

TEST(RelativeMpcControllerTest, ControlIncrementConstraintLimitsFirstAndFutureControls)
{
  auto parameters = test_parameters();
  parameters.maximum_acceleration_mps2 = 2.0;
  parameters.maximum_acceleration_increment_mps2 = 0.1;
  RelativeMpcController controller(parameters);
  auto input = zero_input();
  input.relative_state.x() = 20.0;
  input.previous_control_xy = Eigen::Vector2d{0.4, -0.2};
  const auto result = initialize_and_solve(controller, input);

  ASSERT_TRUE(result.success) << result.solver_status;
  EXPECT_LE(
    (result.first_control_xy - input.previous_control_xy).cwiseAbs().maxCoeff(),
    0.1 + 1.0e-6);
  Eigen::Vector2d previous = input.previous_control_xy;
  for (const auto & control : result.predicted_controls) {
    EXPECT_LE((control - previous).cwiseAbs().maxCoeff(), 0.1 + 2.0e-3);
    previous = control;
  }
}

TEST(RelativeMpcControllerTest, HardSpeedConstraintLimitsPredictedUavVelocity)
{
  auto parameters = test_parameters();
  parameters.maximum_uav_speed_mps = 0.35;
  parameters.maximum_speed_slack_mps = 0.0;
  parameters.maximum_acceleration_mps2 = 2.0;
  parameters.maximum_acceleration_increment_mps2 = 2.0;
  RelativeMpcController controller(parameters);
  auto input = zero_input();
  input.relative_state.x() = 5.0;
  const auto result = initialize_and_solve(controller, input);

  ASSERT_TRUE(result.success) << result.solver_status;
  for (const auto & state : result.predicted_states) {
    const Eigen::Vector2d uav_velocity = input.deck_velocity_xy - state.tail<2>();
    EXPECT_LE(uav_velocity.cwiseAbs().maxCoeff(), 0.35 + 3.0e-3);
  }
}

TEST(RelativeMpcControllerTest, PredictedTrajectorySatisfiesDiscreteDynamics)
{
  RelativeMpcController controller(test_parameters());
  auto input = zero_input();
  input.relative_state = Eigen::Vector4d{1.0, -0.5, 0.2, -0.1};
  input.deck_acceleration_xy = Eigen::Vector2d{0.1, 0.05};
  const auto result = initialize_and_solve(controller, input);
  ASSERT_TRUE(result.success) << result.solver_status;
  const auto model = RelativeMpcController::discrete_model(0.05);

  for (std::size_t step = 0; step < result.predicted_controls.size(); ++step) {
    const Eigen::Vector4d expected =
      model.a * result.predicted_states[step] +
      model.b * result.predicted_controls[step] +
      model.e * *input.deck_acceleration_xy;
    EXPECT_TRUE(result.predicted_states[step + 1U].isApprox(expected, 3.0e-4));
  }
}

TEST(RelativeMpcControllerTest, SecondSolveUsesWarmStart)
{
  RelativeMpcController controller(test_parameters());
  ASSERT_TRUE(controller.initialize());
  auto input = zero_input();
  input.relative_state.x() = 1.0;
  const auto first = controller.solve(input);
  input.relative_state.x() = 0.9;
  const auto second = controller.solve(input);

  ASSERT_TRUE(first.success) << first.solver_status;
  ASSERT_TRUE(second.success) << second.solver_status;
  EXPECT_FALSE(first.warm_start_applied);
  EXPECT_TRUE(second.warm_start_applied);
}

TEST(RelativeMpcControllerTest, ResetClearsWarmStartHistory)
{
  RelativeMpcController controller(test_parameters());
  ASSERT_TRUE(controller.initialize());
  auto input = zero_input();
  input.relative_state.x() = 1.0;
  ASSERT_TRUE(controller.solve(input).success);
  controller.reset();
  const auto after_reset = controller.solve(input);

  ASSERT_TRUE(after_reset.success) << after_reset.solver_status;
  EXPECT_FALSE(after_reset.warm_start_applied);
}

TEST(RelativeMpcControllerTest, InfeasibleSpeedConstraintRequestsFallback)
{
  auto parameters = test_parameters();
  parameters.maximum_uav_speed_mps = 0.1;
  parameters.maximum_speed_slack_mps = 0.0;
  RelativeMpcController controller(parameters);
  auto input = zero_input();
  input.relative_state.z() = -1.0;
  const auto result = initialize_and_solve(controller, input);

  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.fallback_required);
  EXPECT_TRUE(result.solver_called);
  EXPECT_EQ(result.status, RelativeMpcStatus::kPrimalInfeasible);
  EXPECT_EQ(result.predicted_states.size(), 0U);
  EXPECT_TRUE(result.first_control_xy.isZero());
}

TEST(RelativeMpcControllerTest, MaximumIterationStatusRequestsFallback)
{
  auto parameters = test_parameters();
  parameters.maximum_iterations = 1;
  parameters.absolute_tolerance = 1.0e-12;
  parameters.relative_tolerance = 1.0e-12;
  RelativeMpcController controller(parameters);
  auto input = zero_input();
  input.relative_state = Eigen::Vector4d{20.0, -10.0, 2.0, -1.0};
  const auto result = initialize_and_solve(controller, input);

  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.fallback_required);
  EXPECT_TRUE(result.solver_called);
  EXPECT_TRUE(
    result.status == RelativeMpcStatus::kMaximumIterations ||
    result.status == RelativeMpcStatus::kTimeLimit ||
    result.status == RelativeMpcStatus::kSolvedInaccurate);
}

TEST(RelativeMpcControllerTest, NaNAndInfInputsNeverCallSolver)
{
  RelativeMpcController controller(test_parameters());
  ASSERT_TRUE(controller.initialize());

  auto nan_input = zero_input();
  nan_input.relative_state.x() = std::numeric_limits<double>::quiet_NaN();
  const auto nan_result = controller.solve(nan_input);
  EXPECT_EQ(nan_result.status, RelativeMpcStatus::kInvalidInput);
  EXPECT_FALSE(nan_result.solver_called);
  EXPECT_TRUE(nan_result.fallback_required);
  EXPECT_TRUE(nan_result.first_control_xy.allFinite());

  auto inf_input = zero_input();
  inf_input.deck_velocity_xy.y() = std::numeric_limits<double>::infinity();
  const auto inf_result = controller.solve(inf_input);
  EXPECT_EQ(inf_result.status, RelativeMpcStatus::kInvalidInput);
  EXPECT_FALSE(inf_result.solver_called);
  EXPECT_TRUE(inf_result.fallback_required);
  EXPECT_TRUE(inf_result.first_control_xy.allFinite());
}

TEST(RelativeMpcControllerTest, SolverMustBeInitializedExplicitly)
{
  RelativeMpcController controller(test_parameters());
  const auto result = controller.solve(zero_input());

  EXPECT_FALSE(controller.initialized());
  EXPECT_EQ(result.status, RelativeMpcStatus::kNotInitialized);
  EXPECT_FALSE(result.solver_called);
  EXPECT_TRUE(result.fallback_required);
}

TEST(RelativeMpcControllerTest, RecoversAfterInvalidInputAndInfeasibleSolve)
{
  RelativeMpcController controller(test_parameters());
  ASSERT_TRUE(controller.initialize());

  auto invalid = zero_input();
  invalid.dt_s = 0.0;
  EXPECT_EQ(controller.solve(invalid).status, RelativeMpcStatus::kInvalidInput);

  auto valid = zero_input();
  valid.relative_state.x() = 0.5;
  const auto recovered = controller.solve(valid);
  EXPECT_TRUE(recovered.success) << recovered.solver_status;
  EXPECT_FALSE(recovered.fallback_required);
}

TEST(RelativeMpcControllerTest, InvalidParametersAreRejected)
{
  auto parameters = test_parameters();
  parameters.sample_period_s = 0.0;
  EXPECT_THROW(RelativeMpcController controller(parameters), std::invalid_argument);

  parameters = test_parameters();
  parameters.horizon_steps = 1;
  EXPECT_THROW(RelativeMpcController controller(parameters), std::invalid_argument);

  parameters = test_parameters();
  parameters.control_weights.x() = -1.0;
  EXPECT_THROW(RelativeMpcController controller(parameters), std::invalid_argument);

  parameters = test_parameters();
  parameters.maximum_acceleration_mps2 =
    std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(RelativeMpcController controller(parameters), std::invalid_argument);

  parameters = test_parameters();
  parameters.relative_speed_envelope_maximum_mps = 0.0;
  EXPECT_THROW(RelativeMpcController controller(parameters), std::invalid_argument);

  parameters = test_parameters();
  parameters.relative_speed_envelope_slack_weight = 0.0;
  EXPECT_THROW(RelativeMpcController controller(parameters), std::invalid_argument);
}

TEST(RelativeMpcControllerTest, OutputIsContinuousAcrossSuccessiveCommands)
{
  auto parameters = test_parameters();
  parameters.maximum_acceleration_increment_mps2 = 0.08;
  RelativeMpcController controller(parameters);
  ASSERT_TRUE(controller.initialize());

  auto input = zero_input();
  input.relative_state.x() = 10.0;
  const auto first = controller.solve(input);
  ASSERT_TRUE(first.success) << first.solver_status;

  input.previous_control_xy = first.first_control_xy;
  input.relative_state.x() = -10.0;
  const auto switched = controller.solve(input);
  ASSERT_TRUE(switched.success) << switched.solver_status;
  EXPECT_LE(
    (switched.first_control_xy - first.first_control_xy).cwiseAbs().maxCoeff(),
    0.08 + 1.0e-6);
}

TEST(RelativeMpcControllerTest, ControllerOnlyProducesHorizontalControl)
{
  RelativeMpcController controller(test_parameters());
  auto input = zero_input();
  input.relative_state = Eigen::Vector4d{1.0, 2.0, 0.1, 0.2};
  const auto result = initialize_and_solve(controller, input);

  ASSERT_TRUE(result.success) << result.solver_status;
  EXPECT_EQ(result.first_control_xy.size(), 2);
  EXPECT_EQ(result.current_relative_state.size(), 4);
  EXPECT_TRUE(result.first_control_xy.allFinite());
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
