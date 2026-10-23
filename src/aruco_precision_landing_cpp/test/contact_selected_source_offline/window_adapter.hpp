// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "qualified_source.hpp"
#include "aruco_precision_landing_cpp/contact_window_task.hpp"
namespace aruco_precision_landing_cpp::selected_qualified_source
{
/**
 * @brief 同一认证g=.005源绑定调用方实际状态/cache，无GT、重置或状态投影。
 * @param frame 新派生Producer结果，包含原21锚和全部201原球；episode只作来源标签。
 * @param state/previous/parameters 调用方当前NED/FRD执行估计与actual previous。
 * @param generation 原binder generation；身份失配仍由共享guard/窗口拒绝。
 * @return 原窗口输入及全部20端点；H0保留原21锚，不补造可信dense。
 */
inline ContactWindowInput forecast(const Frame & frame, const TerminalNominalState & state,
  const TerminalNominalControl & previous, const TerminalNominalParameters & parameters,
  std::uint64_t generation)
{
  const auto & packet = frame.packet; const auto & coarse = frame.raw.coarse;
  const auto & episode = frame.episode;
  ContactWindowInput out; auto & f = out.forecast; auto & r = f.request;
  const auto & o = packet.origin;
  r.x0 = state; r.previous_control = previous; r.parameters = parameters;
  r.expected_epoch = o.epoch; r.request_sequence = o.sequence; r.request_time_s = o.origin_time;
  auto & t = r.trajectory; t.epoch = o.epoch;
  t.epoch_origin_s = t.source_time_s = t.evaluation_time_s = o.origin_time;
  t.provenance = "SELECTED_PROCESS_NOISE_CANONICAL_EXACT_ODOMETRY:" + episode; t.known_synthetic = false;
  t.prediction_contract = std::string("OFFLINE_SIMULATION_JOINT_DERIVED_ESTIMATED_NODES:") + kProof;
  for (const auto & m : coarse) {
    TerminalDeckNode node; node.position_ned_m = m.p; node.velocity_ned_mps = m.v;
    node.orientation_deck_up_to_ned = m.q;
    node.angular_velocity_deck_radps = m.q.toRotationMatrix().transpose() * m.w;
    t.node_times_s.push_back(m.tau); t.nodes.push_back(node);
  }
  auto & p = f.packet; p.clock = ContactPredictionClock::kSynthetic;
  p.position_frame = ContactPredictionFrame::kLocalNed; p.epoch = o.epoch; p.sequence = o.sequence;
  p.observation_time_s = o.observation_time; p.origin_time_s = o.origin_time;
  p.publish_time_s = o.publish_time; p.receive_time_s = o.receive_time;
  p.maximum_observation_age_s = p.maximum_transport_age_s = 0.;
  p.prediction_valid = o.valid; p.tail_or_ood = o.tail_or_ood; p.deck_motion = {2., 5., 3., 1.};
  p.artifact_id = t.provenance; p.artifact_sha256 = kArtifact;
  p.simulation_domain = ContactPredictionDomain::kCanonicalSimulationExactOdometry;
  p.simulation_qualification_sha256 = kQualification; p.simulation_derived_proof_sha256 = kProof;
  for (auto & c : p.channels) {c = {ContactPredictionScope::kSimulationJointContinuous, packet.trusted_horizon};}
  const auto add = [&](const op::Mean & m, const op::Bounds & b) {
      ContactPredictionPoint point; auto & mean = point.mean;
      mean.relative_time_s = m.tau; mean.position_ned_m = m.p; mean.velocity_ned_mps = m.v;
      mean.acceleration_ned_mps2 = m.a; mean.orientation_deck_to_ned = m.q;
      mean.angular_velocity_ned_radps = m.w; mean.angular_acceleration_ned_radps2 = m.alpha;
      point.error = {b.p, b.v, b.r, b.w}; point.required_channels = 15;
      f.points.push_back({o.origin_time + m.tau, p.points.size()}); p.points.push_back(point);
    };
  if (packet.accepted) {for (const auto & point : packet.dense) {add(point.mean, point.error);}}
  else {for (std::size_t j = 0; j < coarse.size(); ++j) {add(coarse[j], pe::kBounds.at(j * 10));}}
  auto & a = f.initial; a.clock = p.clock; a.epoch = o.epoch; a.expected_generation = generation;
  a.source_sequence = o.sequence;
  a.now_s = a.execution_anchor_time_s = a.interval_begin_s = a.interval_end_s = o.origin_time;
  a.execution.state = state; a.execution.previous_control = a.execution.control = previous;
  a.execution.parameters = parameters; a.execution.uav_motion = {5., 20., 3., 4.};
  a.execution.uav = {.0001, .0001, .0001, .0001};
  f.thrust_error_n = .001; f.rate_error_radps = .0001; f.reserve_constraint_margins = true;
  for (const auto & e : packet.endpoints) {out.terminal_times_s.push_back(o.origin_time + e.tau);}
  return out;
}
}  // namespace aruco_precision_landing_cpp::selected_qualified_source
