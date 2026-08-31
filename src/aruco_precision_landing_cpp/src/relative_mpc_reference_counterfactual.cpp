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
  RelativeMpcParameters parameters;
  RelativeMpcController zero_reference_controller(parameters);
  RelativeMpcController offset_reference_controller(parameters);
  if (!zero_reference_controller.initialize() || !offset_reference_controller.initialize()) {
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
    double reference_x = 0.0;
    double reference_y = 0.0;
    if (!(std::cin >>
      input.relative_state.x() >> input.relative_state.y() >>
      input.relative_state.z() >> input.relative_state.w() >>
      input.deck_velocity_xy.x() >> input.deck_velocity_xy.y() >>
      acceleration_valid >> acceleration_x >> acceleration_y >>
      input.previous_control_xy.x() >> input.previous_control_xy.y() >>
      reference_x >> reference_y))
    {
      std::cerr << "invalid input row after time " << time_s << "\n";
      return 3;
    }
    input.dt_s = parameters.sample_period_s;
    if (acceleration_valid != 0) {
      input.deck_acceleration_xy = Eigen::Vector2d{acceleration_x, acceleration_y};
    }

    RelativeMpcInput zero_input = input;
    zero_input.relative_position_reference_xy.reset();
    const auto zero_result = zero_reference_controller.solve(zero_input);

    RelativeMpcInput offset_input = input;
    offset_input.relative_position_reference_xy = Eigen::Vector2d{reference_x, reference_y};
    const auto offset_result = offset_reference_controller.solve(offset_input);

    std::cout << time_s << ' '
              << (zero_result.success ? 1 : 0) << ' '
              << zero_result.first_control_xy.x() << ' '
              << zero_result.first_control_xy.y() << ' '
              << zero_result.solve_time_ms << ' '
              << zero_result.active_constraints << ' '
              << (offset_result.success ? 1 : 0) << ' '
              << offset_result.first_control_xy.x() << ' '
              << offset_result.first_control_xy.y() << ' '
              << offset_result.solve_time_ms << ' '
              << offset_result.active_constraints << '\n';
  }
  return 0;
}
