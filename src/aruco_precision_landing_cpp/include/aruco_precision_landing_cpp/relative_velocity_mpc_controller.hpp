// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#ifndef ARUCO_PRECISION_LANDING_CPP__RELATIVE_VELOCITY_MPC_CONTROLLER_HPP_
#define ARUCO_PRECISION_LANDING_CPP__RELATIVE_VELOCITY_MPC_CONTROLLER_HPP_

#include "aruco_precision_landing_cpp/relative_mpc_controller.hpp"

#include <cstddef>
#include <memory>
#include <vector>

#include <Eigen/Core>

namespace aruco_precision_landing_cpp
{

struct RelativeVelocityMpcParameters
{
  double sample_period_s{0.05};
  int horizon_steps{20};
  Eigen::Vector2d position_weights{Eigen::Vector2d{8.0, 8.0}};
  Eigen::Vector2d terminal_position_weights{Eigen::Vector2d{16.0, 16.0}};
  Eigen::Vector2d relative_velocity_weights{Eigen::Vector2d{2.0, 2.0}};
  Eigen::Vector2d velocity_increment_weights{Eigen::Vector2d{1.0, 1.0}};
  double maximum_velocity_mps{2.0};
  double maximum_velocity_increment_mps{0.075};
  int maximum_iterations{1000};
  double absolute_tolerance{1.0e-4};
  double relative_tolerance{1.0e-4};
  double time_limit_s{0.02};
  bool warm_start_enabled{true};
};

struct RelativeVelocityMpcInput
{
  Eigen::Vector2d relative_position_xy{Eigen::Vector2d::Zero()};
  Eigen::Vector2d deck_velocity_xy{Eigen::Vector2d::Zero()};
  Eigen::Vector2d previous_velocity_command_xy{Eigen::Vector2d::Zero()};
  double dt_s{0.05};
};

struct RelativeVelocityMpcResult
{
  RelativeMpcStatus status{RelativeMpcStatus::kNotInitialized};
  bool success{false};
  bool fallback_required{true};
  bool solver_called{false};
  bool warm_start_applied{false};
  double solve_time_ms{0.0};
  int iteration_count{0};
  double objective{0.0};
  Eigen::Vector2d first_velocity_command_xy{Eigen::Vector2d::Zero()};
  std::vector<Eigen::Vector2d> predicted_relative_positions;
  std::vector<Eigen::Vector2d> predicted_velocity_commands;
};

class RelativeVelocityMpcController
{
public:
  explicit RelativeVelocityMpcController(const RelativeVelocityMpcParameters & parameters);
  ~RelativeVelocityMpcController();

  RelativeVelocityMpcController(const RelativeVelocityMpcController &) = delete;
  RelativeVelocityMpcController & operator=(const RelativeVelocityMpcController &) = delete;
  RelativeVelocityMpcController(RelativeVelocityMpcController &&) noexcept;
  RelativeVelocityMpcController & operator=(RelativeVelocityMpcController &&) noexcept;

  bool initialize();
  RelativeVelocityMpcResult solve(const RelativeVelocityMpcInput & input);
  void reset();
  bool initialized() const;
  std::size_t variable_count() const;
  std::size_t constraint_count() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace aruco_precision_landing_cpp

#endif  // ARUCO_PRECISION_LANDING_CPP__RELATIVE_VELOCITY_MPC_CONTROLLER_HPP_
