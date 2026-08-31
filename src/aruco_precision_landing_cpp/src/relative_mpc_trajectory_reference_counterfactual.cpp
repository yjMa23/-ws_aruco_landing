// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/relative_mpc_controller.hpp"

#include <iomanip>
#include <iostream>
#include <vector>

#include <Eigen/Core>

using aruco_precision_landing_cpp::RelativeMpcController;
using aruco_precision_landing_cpp::RelativeMpcInput;
using aruco_precision_landing_cpp::RelativeMpcParameters;

int main()
{
  RelativeMpcParameters parameters;
  RelativeMpcController baseline_controller(parameters);
  RelativeMpcController candidate_controller(parameters);
  if (!baseline_controller.initialize() || !candidate_controller.initialize()) {
    std::cerr << "failed to initialize RelativeMpcController\n";
    return 2;
  }

  const std::size_t reference_count =
    static_cast<std::size_t>(parameters.horizon_steps + 1);
  std::cout << std::setprecision(17);
  double time_s = 0.0;
  while (std::cin >> time_s) {
    RelativeMpcInput input;
    int acceleration_valid = 0;
    double acceleration_x = 0.0;
    double acceleration_y = 0.0;
    if (!(std::cin >>
      input.relative_state.x() >> input.relative_state.y() >>
      input.relative_state.z() >> input.relative_state.w() >>
      input.deck_velocity_xy.x() >> input.deck_velocity_xy.y() >>
      acceleration_valid >> acceleration_x >> acceleration_y >>
      input.previous_control_xy.x() >> input.previous_control_xy.y()))
    {
      std::cerr << "invalid input row after time " << time_s << "\n";
      return 3;
    }
    input.dt_s = parameters.sample_period_s;
    if (acceleration_valid != 0) {
      input.deck_acceleration_xy = Eigen::Vector2d{acceleration_x, acceleration_y};
    }

    std::vector<Eigen::Vector2d> references(reference_count, Eigen::Vector2d::Zero());
    for (std::size_t step = 0; step < reference_count; ++step) {
      if (!(std::cin >> references[step].x() >> references[step].y())) {
        std::cerr << "missing trajectory reference at time " << time_s
                  << " step " << step << "\n";
        return 4;
      }
    }

    RelativeMpcInput baseline_input = input;
    baseline_input.relative_position_reference_xy.reset();
    baseline_input.relative_position_reference_trajectory_xy.reset();
    const auto baseline = baseline_controller.solve(baseline_input);

    RelativeMpcInput candidate_input = input;
    candidate_input.relative_position_reference_xy.reset();
    candidate_input.relative_position_reference_trajectory_xy = references;
    const auto candidate = candidate_controller.solve(candidate_input);

    std::cout << time_s << ' '
              << (baseline.success ? 1 : 0) << ' '
              << baseline.first_control_xy.x() << ' '
              << baseline.first_control_xy.y() << ' '
              << baseline.solve_time_ms << ' '
              << baseline.active_constraints << ' '
              << (candidate.success ? 1 : 0) << ' '
              << candidate.first_control_xy.x() << ' '
              << candidate.first_control_xy.y() << ' '
              << candidate.solve_time_ms << ' '
              << candidate.active_constraints << '\n';
  }
  return 0;
}
