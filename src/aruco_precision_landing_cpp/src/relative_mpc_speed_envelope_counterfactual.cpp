// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/relative_mpc_controller.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <string>

#include <Eigen/Core>

using aruco_precision_landing_cpp::RelativeMpcController;
using aruco_precision_landing_cpp::RelativeMpcInput;
using aruco_precision_landing_cpp::RelativeMpcParameters;

int main(int argc, char ** argv)
{
  int polygon_sides = 16;
  if (argc == 2) {
    polygon_sides = std::stoi(argv[1]);
  } else if (argc != 1) {
    std::cerr << "usage: relative_mpc_speed_envelope_counterfactual [8|16]\n";
    return 1;
  }
  if (polygon_sides != 8 && polygon_sides != 16) {
    std::cerr << "polygon sides must be 8 or 16\n";
    return 1;
  }

  RelativeMpcParameters baseline_parameters;
  RelativeMpcParameters envelope_parameters = baseline_parameters;
  envelope_parameters.relative_speed_envelope_enabled = true;
  envelope_parameters.relative_speed_envelope_polygon_sides = polygon_sides;
  envelope_parameters.relative_speed_envelope_maximum_mps = 0.15;
  envelope_parameters.relative_speed_envelope_slack_weight = 1000.0;
  envelope_parameters.relative_speed_envelope_maximum_slack_mps = 2.0;

  RelativeMpcController baseline_controller(baseline_parameters);
  RelativeMpcController envelope_controller(envelope_parameters);
  if (!baseline_controller.initialize() || !envelope_controller.initialize()) {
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
    const auto envelope = envelope_controller.solve(input);
    double envelope_max_slack = 0.0;
    if (!envelope.relative_speed_envelope_slacks.empty()) {
      envelope_max_slack = *std::max_element(
        envelope.relative_speed_envelope_slacks.begin(),
        envelope.relative_speed_envelope_slacks.end());
    }

    std::cout << time_s << ' '
              << (baseline.success ? 1 : 0) << ' '
              << baseline.first_control_xy.x() << ' '
              << baseline.first_control_xy.y() << ' '
              << baseline.solve_time_ms << ' '
              << baseline.active_constraints << ' '
              << (envelope.success ? 1 : 0) << ' '
              << envelope.first_control_xy.x() << ' '
              << envelope.first_control_xy.y() << ' '
              << envelope.solve_time_ms << ' '
              << envelope.active_constraints << ' '
              << envelope_max_slack << '\n';
  }
  return 0;
}
