// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <iomanip>
#include <iostream>
#include <sstream>
#include "aruco_precision_landing_cpp/contact_uncertainty_tightening.hpp"

using namespace aruco_precision_landing_cpp;

int main()
{
  std::cout << std::setprecision(17);
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream row(line);
    Eigen::Matrix<double, 90, 1> v;
    bool parsed = true;
    for (int k = 0; k < v.size(); ++k) {if (!(row >> v(k))) {parsed = false; break;}}
    std::string extra;
    if (!parsed || (row >> extra)) {std::cout << "INVALID_ROW\n"; continue;}
    ContactUncertaintyInput i;
    i.state.position_com_ned_m = v.segment<3>(0);
    i.state.velocity_com_ned_mps = v.segment<3>(3);
    i.state.orientation_body_frd_to_ned = {v(6), v(7), v(8), v(9)};
    i.control = {v(10), v.segment<3>(11)};
    i.previous_control = {v(14), v.segment<3>(15)};
    i.deck.position_ned_m = v.segment<3>(18); i.deck.velocity_ned_mps = v.segment<3>(21);
    i.deck.orientation_deck_up_to_ned = {v(24), v(25), v(26), v(27)};
    i.deck.angular_velocity_deck_radps = v.segment<3>(28);
    i.deck.desired_contact_position_deck_m = v.segment<3>(31);
    i.deck.desired_contact_velocity_deck_mps = v.segment<3>(34);
    const auto p = v.segment<33>(37).eval();
    i.parameters.evidence = "SYNTHETIC_DEVELOPMENT";
    i.parameters.mass_kg = p(0); i.parameters.gravity_mps2 = p(1);
    i.parameters.inertia_com_body_kgm2 << p(2), p(5), p(6), p(5), p(3), p(7), p(6), p(7), p(4);
    i.parameters.r_bg_body_m = p.segment<3>(8); i.parameters.r_bc_body_m = p.segment<3>(11);
    i.parameters.r_dc_deck_m = p.segment<3>(14);
    for (int k = 0; k < 4; ++k) {i.parameters.support_points_body_m[k] = p.segment<3>(17 + 3 * k);}
    i.parameters.deck_half_length_x_m = p(29); i.parameters.deck_half_width_y_m = p(30);
    i.parameters.restitution = p(31); i.parameters.smooth_positive_epsilon_mps = p(32);
    i.uav = {v(70), v(71), v(72), v(73)};
    i.deck_error = {v(74), v(75), v(76), v(77)};
    i.thrust_error_n = v(78); i.previous_thrust_error_n = v(79);
    i.previous_rate_error_radps = v(80); i.time_error_s = v(81);
    i.uav_motion = {v(82), v(83), v(84), v(85)};
    i.deck_motion = {v(86), v(87), v(88), v(89)};
    const auto r = ContactUncertaintyTightening::evaluate(i);
    if (!r.valid) {std::cout << "INVALID " << r.failure_reason << '\n'; continue;}
    std::cout << r.feasible;
    for (double x : r.path_lower) {std::cout << ' ' << x;}
    for (double x : r.terminal_lower) {std::cout << ' ' << x;}
    for (double x : r.position_error_bounds_m) {std::cout << ' ' << x;}
    for (double x : r.velocity_error_bounds_mps) {std::cout << ' ' << x;}
    std::cout << ' ' << r.attitude_error_upper_rad << ' ' << r.angular_error_upper_radps << ' '
              << r.effective_mass_upper_kg << ' ' << r.normal_velocity_lower_mps << ' '
              << r.normal_velocity_upper_mps << ' ' << r.numerically_resolved << '\n';
  }
}
