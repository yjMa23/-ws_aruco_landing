// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/relative_mpc_controller.hpp"

#include <iomanip>
#include <iostream>

#include <Eigen/Core>

using aruco_precision_landing_cpp::RelativeMpcController;
using aruco_precision_landing_cpp::RelativeMpcInput;
using aruco_precision_landing_cpp::RelativeMpcParameters;

int main()
{
  RelativeMpcParameters baseline_parameters;
  RelativeMpcParameters capture_parameters = baseline_parameters;
  capture_parameters.state_weights.z() *= 2.0;
  capture_parameters.state_weights.w() *= 2.0;
  capture_parameters.terminal_state_weights.z() *= 2.0;
  capture_parameters.terminal_state_weights.w() *= 2.0;

  RelativeMpcController baseline_controller(baseline_parameters);
  RelativeMpcController capture_controller(capture_parameters);
  if (!baseline_controller.initialize() || !capture_controller.initialize()) {
    std::cerr << "failed to initialize RelativeMpcController\n";
    return 2;
  }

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
    input.dt_s = baseline_parameters.sample_period_s;
    if (acceleration_valid != 0) {
      input.deck_acceleration_xy = Eigen::Vector2d{acceleration_x, acceleration_y};
    }

    const auto baseline = baseline_controller.solve(input);
    const auto capture = capture_controller.solve(input);
    std::cout << time_s << ' '
              << (baseline.success ? 1 : 0) << ' '
              << baseline.first_control_xy.x() << ' '
              << baseline.first_control_xy.y() << ' '
              << baseline.solve_time_ms << ' '
              << (capture.success ? 1 : 0) << ' '
              << capture.first_control_xy.x() << ' '
              << capture.first_control_xy.y() << ' '
              << capture.solve_time_ms << '\n';
  }
  return 0;
}
