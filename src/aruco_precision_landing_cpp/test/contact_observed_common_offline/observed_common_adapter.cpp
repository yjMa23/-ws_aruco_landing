// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "observed_common_adapter.hpp"
#include "aruco_precision_landing_cpp/contact_relative_state.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

namespace aruco_precision_landing_cpp::observed_common
{
FrozenVerticalInput feedback(const Frame & f, const TerminalNominalState & x,
  const TerminalNominalControl & cache, const TerminalNominalParameters & parameters,
  double visual_short_timeout_s, double visual_long_timeout_s)
{
  if (!(visual_short_timeout_s > 0.) || !(visual_long_timeout_s > visual_short_timeout_s)) {
    throw std::invalid_argument("original visual loss thresholds required");
  }
  FrozenVerticalInput in; in.now_s = f.origin_time; in.horizontal.tracking.dt_s = .05;
  // 实际缓存率的ZOH内COM→B；这里仅用UAV执行状态，不访问独立deck评价器。
  RigidPointKinematics com{x.position_com_ned_m, x.velocity_com_ned_mps,
    parameters.gravity_mps2 * Eigen::Vector3d::UnitZ() - cache.collective_thrust_n / parameters.mass_kg *
    (x.orientation_body_frd_to_ned * Eigen::Vector3d::UnitZ())};
  const auto body = shift_rigid_body_point(com, x.orientation_body_frd_to_ned,
    cache.body_rate_sp_frd_radps, Eigen::Vector3d::Zero(), -parameters.r_bg_body_m);
  if (!body) {throw std::runtime_error("observed common COM-to-B conversion failed");}
  in.body = {body->position_ned_m, body->velocity_ned_mps, body->acceleration_ned_mps2, x.orientation_body_frd_to_ned};
  auto & tracking = in.horizontal.tracking;
  tracking.uav_position_xy = body->position_ned_m.head<2>(); tracking.uav_velocity_xy = body->velocity_ned_mps.head<2>();
  tracking.visual_fresh = f.current_visual_fresh;
  tracking.estimate_age_s = f.quality_observation_age.value_or(std::numeric_limits<double>::infinity());
  in.attitude_age_s = tracking.estimate_age_s;
  in.short_visual_loss = !f.current_visual_fresh && f.quality_observation_age &&
    *f.quality_observation_age > visual_short_timeout_s && *f.quality_observation_age <= visual_long_timeout_s;
  in.land_status.px4_land_status_valid = true;  // 明确offline飞行状态输入，无GT接触/land flags。
  if (!f.raw_prediction_valid) {
    tracking.estimated_state.reset(); in.horizontal.prediction.reset();
    in.deck_roll_rad = in.deck_pitch_rad = std::numeric_limits<double>::quiet_NaN();
    return in;
  }
  const auto & current = f.coarse.front(); TargetStateEstimate estimate;
  estimate.position_ned = current.p; estimate.velocity_ned = current.v; estimate.sample_time_s = f.origin_time;
  // 原baseline仅检查covariance有限；默认零不宣称KF covariance或统计置信度。
  tracking.estimated_state = estimate;
  // coarse已传播到origin；质量age仍保留，CV的原additional lead不能再次叠加receipt age。
  in.estimator_state_age_s = 0.; in.deck_vertical_velocity_ned_mps = current.v.z();
  const auto q = current.q * Eigen::Quaterniond(0., 1., 0., 0.);
  in.deck_roll_rad = std::atan2(2. * (q.w() * q.x() + q.y() * q.z()), 1. - 2. * (q.x() * q.x() + q.y() * q.y()));
  in.deck_pitch_rad = std::asin(std::clamp(2. * (q.w() * q.y() - q.z() * q.x()), -1., 1.));
  if (f.observation.available) {
    tracking.raw_visual_position_xy = (f.observation.relative_position + f.observation.original_body_position).head<2>();
  }
  DeckMotionPrediction prediction; prediction.observation_age_s = f.raw_observation_age;
  prediction.trusted_horizon_s = f.legacy_horizon;
  for (std::size_t j = 0; j < f.coarse.size(); ++j) {
    const auto & m = f.coarse[j]; DeckMotionPredictionPoint p; p.relative_time_s = m.tau;
    p.position_ned_m = m.p - body->position_ned_m; p.velocity_ned_mps = m.v; p.acceleration_ned_mps2 = m.a;
    p.orientation_deck_to_ned = m.q; p.angular_velocity_ned_radps = m.w; p.angular_acceleration_ned_radps2 = m.alpha;
    p.trusted = f.legacy_trusted.at(j); prediction.points.push_back(p);
  }
  in.horizontal.prediction = prediction; return in;
}

ContactWindowInput forecast(const Frame & f, const Source & source,
  const TerminalNominalState & state, const TerminalNominalControl & previous,
  const TerminalNominalParameters & parameters, std::uint64_t generation)
{
  ContactWindowInput out; auto & input = out.forecast; auto & r = input.request;
  r.x0 = state; r.previous_control = previous; r.parameters = parameters;
  r.expected_epoch = f.epoch; r.request_sequence = f.sequence; r.request_time_s = f.origin_time;
  auto & trajectory = r.trajectory;
  trajectory.epoch = f.epoch; trajectory.epoch_origin_s = trajectory.source_time_s = trajectory.evaluation_time_s = f.origin_time;
  trajectory.provenance = "OBSERVED_CANONICAL_EXACT_ODOMETRY:" + f.episode;
  trajectory.known_synthetic = false;
  trajectory.prediction_contract = source.proof_sha() == ContactPredictionGuard::kControllerDevelopmentDerivedProofSha256 ?
    TerminalSyntheticDeckTrajectory::kControllerDevelopmentPredictionContract :
    TerminalSyntheticDeckTrajectory::kSimulationJointPredictionContract;
  for (const auto & m : f.coarse) {
    TerminalDeckNode node; node.position_ned_m = m.p; node.velocity_ned_mps = m.v;
    node.orientation_deck_up_to_ned = m.q;
    // 直接由原NED omega映到deck；禁止forward roundtrip重造源NED数值身份。
    node.angular_velocity_deck_radps = m.q.toRotationMatrix().transpose() * m.w;
    trajectory.node_times_s.push_back(m.tau); trajectory.nodes.push_back(node);
  }
  auto & p = input.packet; p.clock = ContactPredictionClock::kSynthetic;
  p.position_frame = ContactPredictionFrame::kLocalNed; p.epoch = f.epoch; p.sequence = f.sequence;
  p.origin_time_s = f.origin_time; p.publish_time_s = f.packet_publish_time; p.receive_time_s = f.packet_receive_time;
  // 原invalid age=-1造成的INVALID_TIME metadata也保留；不改成fresh或真实硬件clock。
  p.observation_time_s = f.packet_observation_time;
  p.maximum_observation_age_s = p.maximum_transport_age_s = 0.;
  p.prediction_valid = f.raw_prediction_valid; p.deck_motion = {2., 5., 3., 1.};
  p.artifact_id = trajectory.provenance;
  p.artifact_sha256 = observed_prediction_offline::kArtifactSha;
  p.simulation_domain = ContactPredictionDomain::kCanonicalSimulationExactOdometry;
  p.simulation_qualification_sha256 = observed_prediction_offline::kQualificationSha;
  p.simulation_derived_proof_sha256 = source.proof_sha();
  for (auto & channel : p.channels) {channel = {ContactPredictionScope::kSimulationJointContinuous, f.trusted_horizon};}
  const auto add = [&](const observed_prediction_offline::Mean & m, const observed_prediction_offline::Bounds & b) {
      ContactPredictionPoint point; auto & mean = point.mean;
      mean.relative_time_s = m.tau; mean.position_ned_m = m.p; mean.velocity_ned_mps = m.v;
      mean.acceleration_ned_mps2 = m.a; mean.orientation_deck_to_ned = m.q;
      mean.angular_velocity_ned_radps = m.w; mean.angular_acceleration_ned_radps2 = m.alpha;
      point.error = {b.p, b.v, b.r, b.w}; point.required_channels = 0x0f;
      input.points.push_back({f.origin_time + m.tau, p.points.size()}); p.points.push_back(point);
    };
  if (f.continuous_accepted) {for (const auto & point : f.dense) {add(point.mean, point.error);}}
  else if (f.raw_prediction_valid) {
    // H0 source保留原coarse；不补missing dense，也不从旧known-synthetic造合法forecast。
    for (std::size_t j = 0; j < f.coarse.size(); ++j) {add(f.coarse[j], source.grid()[j]);}
  }
  auto & a = input.initial; a.clock = p.clock; a.epoch = f.epoch;
  a.expected_generation = generation; a.source_sequence = f.sequence;
  a.now_s = a.execution_anchor_time_s = a.interval_begin_s = a.interval_end_s = f.origin_time;
  a.execution.state = state; a.execution.previous_control = a.execution.control = previous;
  a.execution.parameters = parameters; a.execution.uav_motion = {5., 20., 3., 4.};
  a.execution.uav = {.0001, .0001, .0001, .0001};
  input.thrust_error_n = .001; input.rate_error_radps = .0001;
  input.reserve_constraint_margins = true;
  // 全20个原endpoint不删除；非法/H0由原guard/task拒绝，必要空集由新scope实际binder证明。
  for (const auto & endpoint : f.endpoints) {out.terminal_times_s.push_back(f.origin_time + endpoint.tau);}
  return out;
}
}  // namespace aruco_precision_landing_cpp::observed_common
