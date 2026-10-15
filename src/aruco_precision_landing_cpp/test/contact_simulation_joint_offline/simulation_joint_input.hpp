// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#ifndef CONTACT_SIMULATION_JOINT_OFFLINE__INPUT_HPP_
#define CONTACT_SIMULATION_JOINT_OFFLINE__INPUT_HPP_
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include "aruco_precision_landing_cpp/contact_window_task.hpp"

namespace simulation_joint_offline
{
using namespace aruco_precision_landing_cpp;
/** @brief 只读已SHA核验的真实first accepted dense摘录；不生成或替换任何mean/球。 */
inline ContactTerminalCandidateInput first_actual()
{
  const char * path = std::getenv("CONTACT_JOINT_FIRST_ACTUAL_DENSE");
  if (!path) {throw std::runtime_error("explicit actual dense fixture required");}
  ContactTerminalCandidateInput in;
  auto & p = in.packet;
  p.epoch = 1; p.sequence = 20; p.clock = ContactPredictionClock::kSynthetic;
  p.position_frame = ContactPredictionFrame::kLocalNed;
  p.observation_time_s = p.origin_time_s = p.publish_time_s = p.receive_time_s = 1000.95;
  p.prediction_valid = true; p.artifact_id = "OBSERVED_FIRST_FIXED_SOURCE";
  p.artifact_sha256 = ContactPredictionGuard::kSimulationJointArtifactSha256;
  p.simulation_domain = ContactPredictionDomain::kCanonicalSimulationExactOdometry;
  p.simulation_qualification_sha256 = ContactPredictionGuard::kSimulationJointQualificationSha256;
  p.simulation_derived_proof_sha256 = ContactPredictionGuard::kSimulationJointDerivedProofSha256;
  p.deck_motion = {2, 5, 3, 1};
  for (auto & c : p.channels) {c = {ContactPredictionScope::kSimulationJointContinuous, 1.0};}
  std::ifstream f(path); std::string line; std::getline(f, line);
  while (std::getline(f, line)) {
    std::stringstream s(line); std::string value; std::vector<std::string> a;
    while (std::getline(s, value, ',')) {a.push_back(value);}
    if (a.size() != 26) {throw std::runtime_error("actual dense row width mismatch");}
    ContactPredictionPoint x;
    x.mean.relative_time_s = std::stod(a[2]);
    x.mean.position_ned_m = {std::stod(a[3]), std::stod(a[4]), std::stod(a[5])};
    x.mean.velocity_ned_mps = {std::stod(a[6]), std::stod(a[7]), std::stod(a[8])};
    x.mean.acceleration_ned_mps2 = {std::stod(a[9]), std::stod(a[10]), std::stod(a[11])};
    x.mean.orientation_deck_to_ned = Eigen::Quaterniond(
      std::stod(a[12]), std::stod(a[13]), std::stod(a[14]), std::stod(a[15]));
    x.mean.angular_velocity_ned_radps = {std::stod(a[16]), std::stod(a[17]), std::stod(a[18])};
    x.mean.angular_acceleration_ned_radps2 = {std::stod(a[19]), std::stod(a[20]), std::stod(a[21])};
    x.error = {std::stod(a[22]), std::stod(a[23]), std::stod(a[24]), std::stod(a[25])};
    x.required_channels = 15; p.points.push_back(x);
  }
  if (p.points.size() != 201) {throw std::runtime_error("actual dense suffix incomplete");}
  auto & r = in.request;
  r.expected_epoch = p.epoch; r.request_sequence = 1; r.request_time_s = p.origin_time_s;
  r.parameters = TerminalNominalModel::synthetic_development_parameters();
  // 该seed仅为显式offline接口fixture；不从GT或未来executed state填入。
  r.x0.position_com_ned_m = p.points.front().mean.position_ned_m + Eigen::Vector3d(0, 0, -.202);
  r.x0.velocity_com_ned_mps = p.points.front().mean.velocity_ned_mps;
  r.previous_control.collective_thrust_n = r.parameters.mass_kg * r.parameters.gravity_mps2;
  r.trajectory.epoch = p.epoch; r.trajectory.epoch_origin_s = p.origin_time_s;
  r.trajectory.source_time_s = r.trajectory.evaluation_time_s = p.origin_time_s;
  r.trajectory.provenance = p.artifact_id;
  r.trajectory.prediction_contract = TerminalSyntheticDeckTrajectory::kSimulationJointPredictionContract;
  r.trajectory.known_synthetic = false;
  for (int k = 0; k <= 200; k += 10) {
    const auto & m = p.points[k].mean; TerminalDeckNode node;
    node.position_ned_m = m.position_ned_m; node.velocity_ned_mps = m.velocity_ned_mps;
    node.orientation_deck_up_to_ned = m.orientation_deck_to_ned;
    node.angular_velocity_deck_radps = m.orientation_deck_to_ned.toRotationMatrix().transpose() * m.angular_velocity_ned_radps;
    r.trajectory.node_times_s.push_back(m.relative_time_s); r.trajectory.nodes.push_back(node);
  }
  r.fixed_terminal_time_s = p.origin_time_s + p.points.back().mean.relative_time_s;
  for (std::size_t k = 0; k < p.points.size(); ++k) {
    in.points.push_back({p.origin_time_s + p.points[k].mean.relative_time_s, k});
  }
  auto & a = in.initial;
  a.clock = p.clock; a.epoch = p.epoch; a.expected_generation = 1; a.source_sequence = p.sequence;
  a.now_s = a.execution_anchor_time_s = a.interval_begin_s = a.interval_end_s = p.origin_time_s;
  a.execution.state = r.x0; a.execution.parameters = r.parameters;
  a.execution.previous_control = a.execution.control = r.previous_control;
  a.execution.uav_motion = {2, 35, 3, 4};
  in.terminal_interval_begin_s = *r.fixed_terminal_time_s;
  return in;
}
}  // namespace simulation_joint_offline
#endif
