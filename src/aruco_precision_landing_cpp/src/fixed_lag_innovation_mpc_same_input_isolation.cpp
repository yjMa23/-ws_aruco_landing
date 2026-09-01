// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/relative_mpc_controller.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>

#include <Eigen/Core>

using aruco_precision_landing_cpp::RelativeMpcController;
using aruco_precision_landing_cpp::RelativeMpcInput;
using aruco_precision_landing_cpp::RelativeMpcParameters;
using aruco_precision_landing_cpp::RelativeMpcResult;

namespace
{

struct ChainStep
{
  RelativeMpcResult result;
  Eigen::Vector2d propagated_previous_control{Eigen::Vector2d::Zero()};
  bool reset{false};
};

ChainStep solve_and_propagate(
  RelativeMpcController & controller,
  RelativeMpcInput input,
  const Eigen::Vector2d & previous_control)
{
  input.previous_control_xy = previous_control;
  ChainStep step;
  step.result = controller.solve(input);
  const bool accepted =
    step.result.success && step.result.first_control_xy.allFinite();
  if (accepted) {
    step.propagated_previous_control = step.result.first_control_xy;
  } else {
    controller.reset();
    step.propagated_previous_control.setZero();
    step.reset = true;
  }
  return step;
}

bool parse_injection_index(int argc, char ** argv, std::int64_t & injection_index)
{
  if (argc == 1) {
    injection_index = -1;
    return true;
  }
  if (argc != 2) {
    return false;
  }
  char * end = nullptr;
  const long long parsed = std::strtoll(argv[1], &end, 10);
  if (end == argv[1] || *end != '\0' || parsed < -1) {
    return false;
  }
  injection_index = static_cast<std::int64_t>(parsed);
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::int64_t injection_index = -1;
  if (!parse_injection_index(argc, argv, injection_index)) {
    std::cerr << "usage: fixed_lag_innovation_mpc_same_input_isolation [shadow_failure_index|-1]\n";
    return 2;
  }

  RelativeMpcParameters parameters;
  RelativeMpcController production_only(parameters);
  RelativeMpcController production_with_shadow(parameters);
  RelativeMpcController shadow_controller(parameters);
  if (!production_only.initialize() ||
    !production_with_shadow.initialize() ||
    !shadow_controller.initialize())
  {
    std::cerr << "failed to initialize RelativeMpcController\n";
    return 3;
  }

  Eigen::Vector2d previous_production_a{Eigen::Vector2d::Zero()};
  Eigen::Vector2d previous_production_b{Eigen::Vector2d::Zero()};
  Eigen::Vector2d previous_shadow{Eigen::Vector2d::Zero()};

  std::cout << std::setprecision(17);
  std::uint64_t row_index = 0;
  double sequence = 0.0;
  while (std::cin >> sequence) {
    RelativeMpcInput common_input;
    int acceleration_valid = 0;
    double acceleration_x = 0.0;
    double acceleration_y = 0.0;
    double shadow_relative_velocity_x = 0.0;
    double shadow_relative_velocity_y = 0.0;
    if (!(std::cin >>
      common_input.relative_state.x() >> common_input.relative_state.y() >>
      common_input.relative_state.z() >> common_input.relative_state.w() >>
      common_input.deck_velocity_xy.x() >> common_input.deck_velocity_xy.y() >>
      acceleration_valid >> acceleration_x >> acceleration_y >>
      shadow_relative_velocity_x >> shadow_relative_velocity_y))
    {
      std::cerr << "invalid input row after sequence " << sequence << "\n";
      return 4;
    }
    if ((acceleration_valid != 0 && acceleration_valid != 1) ||
      !std::isfinite(sequence) || !common_input.relative_state.allFinite() ||
      !common_input.deck_velocity_xy.allFinite() ||
      !std::isfinite(acceleration_x) || !std::isfinite(acceleration_y) ||
      !std::isfinite(shadow_relative_velocity_x) ||
      !std::isfinite(shadow_relative_velocity_y))
    {
      std::cerr << "nonfinite or invalid input row after sequence " << sequence << "\n";
      return 5;
    }
    common_input.dt_s = parameters.sample_period_s;
    if (acceleration_valid != 0) {
      common_input.deck_acceleration_xy = Eigen::Vector2d{acceleration_x, acceleration_y};
    }

    const ChainStep production_a = solve_and_propagate(
      production_only, common_input, previous_production_a);
    const ChainStep production_b = solve_and_propagate(
      production_with_shadow, common_input, previous_production_b);
    previous_production_a = production_a.propagated_previous_control;
    previous_production_b = production_b.propagated_previous_control;

    RelativeMpcInput shadow_input = common_input;
    shadow_input.relative_state.tail<2>() = Eigen::Vector2d{
      shadow_relative_velocity_x, shadow_relative_velocity_y};
    const bool injected =
      injection_index >= 0 && static_cast<std::int64_t>(row_index) == injection_index;
    if (injected) {
      shadow_input.relative_state.x() = std::numeric_limits<double>::quiet_NaN();
    }
    const ChainStep shadow = solve_and_propagate(
      shadow_controller, shadow_input, previous_shadow);
    previous_shadow = shadow.propagated_previous_control;

    std::cout
      << sequence << ' '
      << (production_a.result.success ? 1 : 0) << ' '
      << static_cast<int>(production_a.result.status) << ' '
      << production_a.result.first_control_xy.x() << ' '
      << production_a.result.first_control_xy.y() << ' '
      << production_a.result.active_constraints << ' '
      << previous_production_a.x() << ' '
      << previous_production_a.y() << ' '
      << (production_a.reset ? 1 : 0) << ' '
      << (production_b.result.success ? 1 : 0) << ' '
      << static_cast<int>(production_b.result.status) << ' '
      << production_b.result.first_control_xy.x() << ' '
      << production_b.result.first_control_xy.y() << ' '
      << production_b.result.active_constraints << ' '
      << previous_production_b.x() << ' '
      << previous_production_b.y() << ' '
      << (production_b.reset ? 1 : 0) << ' '
      << (shadow.result.success ? 1 : 0) << ' '
      << static_cast<int>(shadow.result.status) << ' '
      << shadow.result.first_control_xy.x() << ' '
      << shadow.result.first_control_xy.y() << ' '
      << previous_shadow.x() << ' '
      << previous_shadow.y() << ' '
      << (shadow.reset ? 1 : 0) << ' '
      << (injected ? 1 : 0) << '\n';
    ++row_index;
  }
  return 0;
}
