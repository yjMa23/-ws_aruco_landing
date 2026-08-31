// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/relative_velocity_mpc_controller.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>

#include <Eigen/Core>

using aruco_precision_landing_cpp::RelativeVelocityMpcController;
using aruco_precision_landing_cpp::RelativeVelocityMpcInput;
using aruco_precision_landing_cpp::RelativeVelocityMpcParameters;

int main()
{
  RelativeVelocityMpcParameters parameters;
  RelativeVelocityMpcController controller(parameters);
  if (!controller.initialize()) {
    std::cerr << "failed to initialize RelativeVelocityMpcController\n";
    return 2;
  }

  bool have_previous = false;
  double previous_time_s = 0.0;
  Eigen::Vector2d previous_command = Eigen::Vector2d::Zero();
  std::cout << std::setprecision(17);

  double time_s = 0.0;
  while (std::cin >> time_s) {
    RelativeVelocityMpcInput input;
    double uav_vx = 0.0;
    double uav_vy = 0.0;
    if (!(std::cin >> input.relative_position_xy.x() >> input.relative_position_xy.y() >>
      input.deck_velocity_xy.x() >> input.deck_velocity_xy.y() >> uav_vx >> uav_vy))
    {
      std::cerr << "invalid input row after time " << time_s << "\n";
      return 3;
    }
    const bool reset = !have_previous || !std::isfinite(previous_time_s) ||
      time_s <= previous_time_s || time_s - previous_time_s > 0.10;
    if (reset) {
      controller.reset();
      previous_command = Eigen::Vector2d{uav_vx, uav_vy};
    }
    input.previous_velocity_command_xy = previous_command;
    input.dt_s = parameters.sample_period_s;
    const auto result = controller.solve(input);
    if (result.success) {
      previous_command = result.first_velocity_command_xy;
      have_previous = true;
      previous_time_s = time_s;
    } else {
      have_previous = false;
    }
    std::cout << time_s << ' '
              << (result.success ? 1 : 0) << ' '
              << result.first_velocity_command_xy.x() << ' '
              << result.first_velocity_command_xy.y() << ' '
              << result.solve_time_ms << ' '
              << result.iteration_count << ' '
              << (result.warm_start_applied ? 1 : 0) << '\n';
  }
  return 0;
}
