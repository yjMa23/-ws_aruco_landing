// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/relative_velocity_mpc_controller.hpp"

#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

namespace aruco_precision_landing_cpp
{
namespace
{

RelativeVelocityMpcParameters parameters()
{
  RelativeVelocityMpcParameters value;
  value.horizon_steps = 8;
  value.maximum_iterations = 2000;
  value.time_limit_s = 0.05;
  return value;
}

RelativeVelocityMpcInput input()
{
  RelativeVelocityMpcInput value;
  value.dt_s = 0.05;
  return value;
}

TEST(RelativeVelocityMpcControllerTest, DimensionsMatchCompactVelocityCommandQp)
{
  auto p = parameters();
  RelativeVelocityMpcController controller(p);
  const std::size_t n = static_cast<std::size_t>(p.horizon_steps);
  EXPECT_EQ(controller.variable_count(), 4U * n + 2U);
  EXPECT_EQ(controller.constraint_count(), 6U * n + 2U);
}

TEST(RelativeVelocityMpcControllerTest, ZeroPositionErrorTracksDeckVelocityWithinSlewLimit)
{
  auto p = parameters();
  RelativeVelocityMpcController controller(p);
  ASSERT_TRUE(controller.initialize());
  auto in = input();
  in.deck_velocity_xy = Eigen::Vector2d{0.6, -0.4};
  in.previous_velocity_command_xy = Eigen::Vector2d{0.3, -0.2};
  const auto result = controller.solve(in);
  ASSERT_TRUE(result.success) << relative_mpc_status_name(result.status);
  EXPECT_GT(result.first_velocity_command_xy.x(), in.previous_velocity_command_xy.x());
  EXPECT_LT(result.first_velocity_command_xy.y(), in.previous_velocity_command_xy.y());
  EXPECT_LE(
    (result.first_velocity_command_xy - in.previous_velocity_command_xy).cwiseAbs().maxCoeff(),
    p.maximum_velocity_increment_mps + 1.0e-6);
}

TEST(RelativeVelocityMpcControllerTest, PositionErrorCommandsCatchUpBeyondDeckVelocity)
{
  auto p = parameters();
  p.maximum_velocity_increment_mps = 2.0;
  RelativeVelocityMpcController controller(p);
  ASSERT_TRUE(controller.initialize());
  auto in = input();
  in.relative_position_xy = Eigen::Vector2d{0.6, 0.0};
  in.deck_velocity_xy = Eigen::Vector2d{0.2, 0.0};
  in.previous_velocity_command_xy = in.deck_velocity_xy;
  const auto result = controller.solve(in);
  ASSERT_TRUE(result.success) << relative_mpc_status_name(result.status);
  EXPECT_GT(result.first_velocity_command_xy.x(), in.deck_velocity_xy.x());
  EXPECT_NEAR(result.first_velocity_command_xy.y(), 0.0, 1.0e-5);
}

TEST(RelativeVelocityMpcControllerTest, VelocityAndIncrementConstraintsHoldAcrossHorizon)
{
  auto p = parameters();
  p.maximum_velocity_mps = 0.8;
  p.maximum_velocity_increment_mps = 0.05;
  RelativeVelocityMpcController controller(p);
  ASSERT_TRUE(controller.initialize());
  auto in = input();
  in.relative_position_xy = Eigen::Vector2d{10.0, -10.0};
  in.deck_velocity_xy = Eigen::Vector2d{0.7, -0.7};
  in.previous_velocity_command_xy = Eigen::Vector2d{0.2, -0.2};
  const auto result = controller.solve(in);
  ASSERT_TRUE(result.success) << relative_mpc_status_name(result.status);
  Eigen::Vector2d previous = in.previous_velocity_command_xy;
  for (const auto & command : result.predicted_velocity_commands) {
    EXPECT_LE(command.cwiseAbs().maxCoeff(), p.maximum_velocity_mps + 2.0e-3);
    EXPECT_LE(
      (command - previous).cwiseAbs().maxCoeff(),
      p.maximum_velocity_increment_mps + 2.0e-3);
    previous = command;
  }
}

TEST(RelativeVelocityMpcControllerTest, PredictedDynamicsMatchVelocityCommandModel)
{
  auto p = parameters();
  RelativeVelocityMpcController controller(p);
  ASSERT_TRUE(controller.initialize());
  auto in = input();
  in.relative_position_xy = Eigen::Vector2d{0.4, -0.2};
  in.deck_velocity_xy = Eigen::Vector2d{0.3, 0.1};
  in.previous_velocity_command_xy = Eigen::Vector2d{0.2, 0.0};
  const auto result = controller.solve(in);
  ASSERT_TRUE(result.success) << relative_mpc_status_name(result.status);
  for (std::size_t step = 0; step < result.predicted_velocity_commands.size(); ++step) {
    const Eigen::Vector2d expected = result.predicted_relative_positions[step] +
      p.sample_period_s * (in.deck_velocity_xy - result.predicted_velocity_commands[step]);
    EXPECT_TRUE(result.predicted_relative_positions[step + 1U].isApprox(expected, 3.0e-4));
  }
}

TEST(RelativeVelocityMpcControllerTest, WarmStartAndResetAreDeterministic)
{
  RelativeVelocityMpcController controller(parameters());
  ASSERT_TRUE(controller.initialize());
  auto in = input();
  in.relative_position_xy = Eigen::Vector2d{0.2, -0.1};
  in.deck_velocity_xy = Eigen::Vector2d{0.3, -0.2};
  const auto first = controller.solve(in);
  const auto second = controller.solve(in);
  ASSERT_TRUE(first.success);
  ASSERT_TRUE(second.success);
  EXPECT_FALSE(first.warm_start_applied);
  EXPECT_TRUE(second.warm_start_applied);
  EXPECT_TRUE(first.first_velocity_command_xy.isApprox(second.first_velocity_command_xy, 2.0e-3));
  controller.reset();
  const auto third = controller.solve(in);
  ASSERT_TRUE(third.success);
  EXPECT_FALSE(third.warm_start_applied);
}

TEST(RelativeVelocityMpcControllerTest, RejectsInvalidInputsAndParameters)
{
  auto bad = parameters();
  bad.maximum_velocity_increment_mps = 0.0;
  EXPECT_THROW(RelativeVelocityMpcController controller(bad), std::invalid_argument);

  RelativeVelocityMpcController controller(parameters());
  ASSERT_TRUE(controller.initialize());
  auto in = input();
  in.relative_position_xy.x() = std::numeric_limits<double>::quiet_NaN();
  const auto result = controller.solve(in);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.status, RelativeMpcStatus::kInvalidInput);
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
