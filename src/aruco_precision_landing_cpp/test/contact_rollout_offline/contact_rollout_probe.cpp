// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 只读离线完整cell stream验证，不调用solver/plant或发布控制。
#include <iomanip>
#include <iostream>
#include <sstream>
#include "aruco_precision_landing_cpp/contact_candidate_rollout.hpp"
using namespace aruco_precision_landing_cpp;
namespace
{
bool read_packet(std::istream & row, ContactPredictionPacket & p, double & now, int & purpose)
{
    int frame, scope, mask, valid, tail;
    std::size_t count;
    row >> purpose >> frame; p.clock = ContactPredictionClock::kSynthetic;
    p.position_frame = static_cast<ContactPredictionFrame>(frame);
    for (auto & c : p.channels) {
      row >> scope >> c.trusted_horizon_s; c.scope = static_cast<ContactPredictionScope>(scope);
    }
    row >> p.epoch >> p.sequence >> now >> p.observation_time_s >> p.origin_time_s >>
      p.publish_time_s >> p.receive_time_s >> p.maximum_observation_age_s >> p.maximum_transport_age_s;
    for (double & x : p.frozen_origin.position_body_origin_ned_m) {row >> x;}
    row >> p.frozen_origin.position_error_m;
    p.frozen_origin.sample_time_s = p.origin_time_s; p.frozen_origin.epoch = p.epoch;
    p.frozen_origin.clock = p.clock; p.frozen_origin.valid = true;
    row >> p.deck_motion.speed_mps >> p.deck_motion.acceleration_mps2 >>
      p.deck_motion.angular_speed_radps >> p.deck_motion.angular_acceleration_radps2 >>
      valid >> tail >> p.artifact_id >> p.artifact_sha256 >> count;
    p.prediction_valid = valid; p.tail_or_ood = tail;
    if (count > ContactPredictionGuard::kMaximumPoints) {return false;}
    for (std::size_t k = 0; k < count; ++k) {
      ContactPredictionPoint point; auto & d = point.mean; auto & b = point.error;
      row >> d.relative_time_s;
      for (double & x : d.position_ned_m) {row >> x;}
      for (double & x : d.velocity_ned_mps) {row >> x;}
      for (double & x : d.acceleration_ned_mps2) {row >> x;}
      double w, x, y, z; row >> w >> x >> y >> z; d.orientation_deck_to_ned = {w, x, y, z};
      for (double & v : d.angular_velocity_ned_radps) {row >> v;}
      for (double & v : d.angular_acceleration_ned_radps2) {row >> v;}
      row >> b.position_ned_m >> b.velocity_ned_mps >> b.orientation_rad >>
        b.angular_velocity_ned_radps >> mask; point.required_channels = mask; p.points.push_back(point);
    }
    return static_cast<bool>(row);
}
bool read_use(std::istream & row, const ContactPredictionPacket & p, ContactPredictionUse & u)
{
    u.epoch = p.epoch; u.clock = p.clock; u.source_sequence = p.sequence;
    row >> u.point_index >> u.now_s >> u.execution_anchor_time_s >> u.interval_begin_s >>
      u.interval_end_s >> u.relative_clock_error_s >> u.contact_time_error_s;
    Eigen::Matrix<double, 90, 1> v;
    for (double & x : v) {row >> x;}
    if (!row) {return false;}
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
    const auto physical = v.segment<33>(37).eval();
    i.parameters.evidence = "SYNTHETIC_DEVELOPMENT";
    i.parameters.mass_kg = physical(0); i.parameters.gravity_mps2 = physical(1);
    i.parameters.inertia_com_body_kgm2 << physical(2), physical(5), physical(6), physical(5), physical(3), physical(7), physical(6), physical(7), physical(4);
    i.parameters.r_bg_body_m = physical.segment<3>(8); i.parameters.r_bc_body_m = physical.segment<3>(11);
    i.parameters.r_dc_deck_m = physical.segment<3>(14);
    for (int k = 0; k < 4; ++k) {i.parameters.support_points_body_m[k] = physical.segment<3>(17 + 3 * k);}
    i.parameters.deck_half_length_x_m = physical(29); i.parameters.deck_half_width_y_m = physical(30);
    i.parameters.restitution = physical(31); i.parameters.smooth_positive_epsilon_mps = physical(32);
    i.uav = {v(70), v(71), v(72), v(73)};
    i.deck_error = {v(74), v(75), v(76), v(77)};
    i.thrust_error_n = v(78); i.previous_thrust_error_n = v(79);
    i.previous_rate_error_radps = v(80); i.time_error_s = v(81);
    i.uav_motion = {v(82), v(83), v(84), v(85)};
    i.deck_motion = {v(86), v(87), v(88), v(89)};
    u.execution = i;    u.expected_generation = 1; return static_cast<bool>(row);
}
}
int main()
{
  std::cout << std::setprecision(17); std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream row(line); ContactPredictionPacket p; double now; int purpose;
    if (!read_packet(row, p, now, purpose)) {std::cout << "INVALID_ROW\n"; continue;}
    ContactCandidateRolloutRequest request; std::size_t count;
    bool parsed = read_use(row, p, request.initial); row >> count;
    if (count > TerminalNominalModel::kNominalHorizonSteps) {std::cout << "INVALID_ROW\n"; continue;}
    for (std::size_t k = 0; k < count; ++k) {ContactRolloutHold h; row >> h.end_s >> h.control.collective_thrust_n;
      for (double & x : h.control.body_rate_sp_frd_radps) {row >> x;}
      row >> h.thrust_error_n >> h.rate_error_radps; request.holds.push_back(h);}
    row >> count;
    if (count > ContactPredictionGuard::kMaximumPoints) {std::cout << "INVALID_ROW\n"; continue;}
    for (std::size_t k = 0; k < count; ++k) {ContactRolloutPoint point;
      row >> point.time_s >> point.point_index; request.points.push_back(point);}
    row >> request.terminal_interval_begin_s; std::string extra;
    if (!parsed || !row || (row >> extra)) {std::cout << "INVALID_ROW\n"; continue;}
    ContactPredictionGuard guard(p.epoch, p.clock, static_cast<ContactPredictionPurpose>(purpose));
    guard.ingest(p, now); const auto result = ContactCandidateRollout::build(guard, request); const auto & r = result.coverage;
    std::cout << static_cast<int>(r.status) << ' ' << r.valid << ' ' << r.path_feasible << ' ' << r.terminal_feasible << ' '
      << r.runtime_qualified << ' ' << r.formal_roundoff_qualified << ' ' << r.cells.size();
    if (result.plan) {
      for (double x : r.path_lower) {std::cout << ' ' << x;}
      for (double x : r.terminal_lower) {std::cout << ' ' << x;}
      for (std::size_t k = 0; k < r.cells.size(); ++k) {const auto & c = r.cells[k];
        for (double x : c.path_lower) {std::cout << ' ' << x;}
        for (double x : c.curvature_mps2) {std::cout << ' ' << x;}
        std::cout << ' ' << c.enclosing_duration_s;
        for (double x : c.mean_closure_errors) {std::cout << ' ' << x;}
        const auto & right = result.plan->cells[k].right.execution;
        for (double x : TerminalNominalModel::pack_state(right.state)) {std::cout << ' ' << x;}
        std::cout << ' ' << right.uav.position_m << ' ' << right.uav.velocity_mps << ' '
          << right.uav.orientation_rad << ' ' << right.uav.angular_velocity_radps;
      }
    }
    std::cout << '\n';
  }
}
