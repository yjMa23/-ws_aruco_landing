// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "aruco_precision_landing_cpp/contact_terminal_candidate.hpp"
#ifdef CONTACT_CANDIDATE_RESERVATION
#include "aruco_precision_landing_cpp/contact_candidate_reservation.hpp"
#endif
#include <algorithm>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace aruco_precision_landing_cpp
{
namespace
{
bool nonnegative(double x) {return std::isfinite(x) && x >= 0;}
ContactPredictionPurpose offline_purpose(ContactPredictionPurpose purpose)
{
  if (purpose != ContactPredictionPurpose::kOfflineKnownSynthetic &&
    !contact_prediction_uses_simulation_source(purpose))
  {throw std::invalid_argument("candidate requires explicit offline prediction purpose");}
  return purpose;
}
double up(double x) {return std::nextafter(x, INFINITY);}
double add(double a, double b) {return a == 0 ? b : (b == 0 ? a : up(a + b));}
double mul(double a, double b) {return a == 0 || b == 0 ? 0 : up(a * b);}
double norm_up(const Eigen::Vector3d & v)
{
  double s = 0; for (int i = 0; i < 3; ++i) {s = add(s, mul(std::abs(v(i)), std::abs(v(i))));}
  return s == 0 ? 0 : up(std::sqrt(s));
}
bool state_same(const TerminalNominalState & a, const TerminalNominalState & b)
{
  return (TerminalNominalModel::pack_state(a).array() == TerminalNominalModel::pack_state(b).array()).all();
}
bool control_same(const TerminalNominalControl & a, const TerminalNominalControl & b)
{
  return (TerminalNominalModel::pack_control(a).array() == TerminalNominalModel::pack_control(b).array()).all();
}
bool parameters_same(const TerminalNominalParameters & a, const TerminalNominalParameters & b)
{
  return a.evidence == b.evidence &&
         (TerminalNominalModel::pack_parameters(a).array() == TerminalNominalModel::pack_parameters(b).array()).all();
}
bool packet_same(const ContactPredictionPacket & a, const ContactPredictionPacket & b)
{
  const auto & x = a.frozen_origin; const auto & y = b.frozen_origin;
  const auto & m = a.deck_motion; const auto & n = b.deck_motion;
  if (a.clock != b.clock || a.position_frame != b.position_frame || a.epoch != b.epoch || a.sequence != b.sequence ||
    a.observation_time_s != b.observation_time_s || a.origin_time_s != b.origin_time_s || a.publish_time_s != b.publish_time_s ||
    a.receive_time_s != b.receive_time_s || a.maximum_observation_age_s != b.maximum_observation_age_s ||
    a.maximum_transport_age_s != b.maximum_transport_age_s || a.artifact_id != b.artifact_id || a.artifact_sha256 != b.artifact_sha256 ||
    a.simulation_domain != b.simulation_domain || a.simulation_qualification_sha256 != b.simulation_qualification_sha256 ||
    a.simulation_derived_proof_sha256 != b.simulation_derived_proof_sha256 ||
    a.prediction_valid != b.prediction_valid || a.tail_or_ood != b.tail_or_ood || a.points.size() != b.points.size() ||
    x.position_body_origin_ned_m != y.position_body_origin_ned_m || x.position_error_m != y.position_error_m ||
    x.sample_time_s != y.sample_time_s || x.epoch != y.epoch || x.clock != y.clock || x.valid != y.valid ||
    m.speed_mps != n.speed_mps || m.acceleration_mps2 != n.acceleration_mps2 ||
    m.angular_speed_radps != n.angular_speed_radps || m.angular_acceleration_radps2 != n.angular_acceleration_radps2)
  {
    return false;
  }
  for (std::size_t k = 0; k < a.channels.size(); ++k) {
    if (a.channels[k].scope != b.channels[k].scope || a.channels[k].trusted_horizon_s != b.channels[k].trusted_horizon_s) {return false;}
  }
  for (std::size_t k = 0; k < a.points.size(); ++k) {
    const auto & p = a.points[k]; const auto & q = b.points[k]; const auto & u = p.mean; const auto & v = q.mean;
    if (p.required_channels != q.required_channels || u.relative_time_s != v.relative_time_s || u.trusted != v.trusted ||
      u.position_ned_m != v.position_ned_m || u.velocity_ned_mps != v.velocity_ned_mps || u.acceleration_ned_mps2 != v.acceleration_ned_mps2 ||
      u.orientation_deck_to_ned.coeffs() != v.orientation_deck_to_ned.coeffs() || u.angular_velocity_ned_radps != v.angular_velocity_ned_radps ||
      u.angular_acceleration_ned_radps2 != v.angular_acceleration_ned_radps2 || p.error.position_ned_m != q.error.position_ned_m ||
      p.error.velocity_ned_mps != q.error.velocity_ned_mps || p.error.orientation_rad != q.error.orientation_rad ||
      p.error.angular_velocity_ned_radps != q.error.angular_velocity_ned_radps)
    {
      return false;
    }
  }
  return true;
}
bool numeric_domain()
{
#ifdef __FAST_MATH__
  return false;
#endif
  return std::numeric_limits<double>::is_iec559 && std::fegetround() == FE_TONEAREST;
}
}  // namespace

ContactReachabilityResult ContactTerminalCandidate::screen(
  const ContactUncertaintyInput & a, const ContactUncertaintyInput & b, double tau)
{
  ContactReachabilityResult r;
  if (!numeric_domain() || !std::isfinite(tau) || tau <= 0 ||
    !TerminalNominalModel::validate_state(a.state) || !TerminalNominalModel::validate_parameters(a.parameters) ||
    !parameters_same(a.parameters, b.parameters) || !b.deck.position_ned_m.allFinite() ||
    !nonnegative(a.uav.position_m) || !nonnegative(a.uav.velocity_mps) ||
    !nonnegative(b.deck_error.position_m) || !nonnegative(b.deck_motion.speed_mps) || !nonnegative(b.time_error_s))
  {
    r.reason = "invalid reachability state/geometry/time/ball/numeric domain"; return r;
  }
  const auto & p = a.parameters; const double dt = add(tau, b.time_error_s);
  const double acceleration = add(p.gravity_mps2, up(30.0 / p.mass_kg));
  double lever = 0;
  for (const auto & foot : p.support_points_body_m) {
    // subtraction也用long-double上界，避免杆臂抵消令半径不足。
    Eigen::Vector3d d;
    for (int i = 0; i < 3; ++i) {
      d(i) = up(static_cast<double>(std::abs(static_cast<long double>(foot(i)) - p.r_bg_body_m(i))));
    }
    lever = std::max(lever, norm_up(d));
  }
  const double capture = add(norm_up({p.deck_half_length_x_m, p.deck_half_width_y_m, .01}), lever);
  double radius = add(a.uav.position_m, mul(a.uav.velocity_mps, dt));
  radius = add(radius, mul(norm_up(a.state.velocity_com_ned_mps), b.time_error_s));
  radius = add(radius, mul(mul(acceleration, mul(dt, dt)), .5));
  radius = add(add(add(radius, capture), b.deck_error.position_m), mul(b.deck_motion.speed_mps, b.time_error_s));
  long double squared = 0;
  for (int i = 0; i < 3; ++i) {
    const long double d = static_cast<long double>(b.deck.position_ned_m(i)) -
      (static_cast<long double>(a.state.position_com_ned_m(i)) + static_cast<long double>(a.state.velocity_com_ned_mps(i)) * tau);
    squared += d * d;
  }
  const double distance = std::nextafter(static_cast<double>(std::sqrt(squared)), -INFINITY);
  const double budget = add(1e-9, mul(2e-12, std::abs(distance)));
  const double separation = std::nextafter(distance - radius - budget, -INFINITY);
  if (!std::isfinite(radius) || !std::isfinite(distance) || !std::isfinite(separation)) {
    r.reason = "reachability arithmetic overflow"; return r;
  }
  r.valid = true; r.not_excluded = separation <= 0; r.distance_lower_m = distance;
  r.radius_upper_m = radius; r.separation_lower_m = separation; return r;
}

ContactVerticalReachabilityResult ContactTerminalCandidate::screen_vertical(
  const ContactUncertaintyInput & a, const ContactUncertaintyInput & b, int steps)
{
  ContactVerticalReachabilityResult r;
  if (!numeric_domain() || steps < 1 || steps > 20 ||
    !TerminalNominalModel::validate_state(a.state) || !TerminalNominalModel::validate_parameters(a.parameters) ||
    !parameters_same(a.parameters, b.parameters) || !TerminalNominalModel::validate_deck_node(b.deck) ||
    !nonnegative(a.uav.position_m) || !nonnegative(a.uav.velocity_mps) || !nonnegative(a.uav.orientation_rad) ||
    !nonnegative(b.deck_error.position_m) || !nonnegative(b.deck_error.velocity_mps) ||
    !nonnegative(b.deck_error.orientation_rad) || !nonnegative(b.deck_error.angular_velocity_radps) ||
    !nonnegative(b.time_error_s))
  {r.reason = "invalid vertical capture state/geometry/ball/numeric domain"; return r;}
  r.valid = true;
  const long double dt = TerminalNominalModel::kNominalDtS, h = steps * dt;
  const auto q = a.state.orientation_body_frd_to_ned.normalized();
  const long double tilt = 2 * std::atan2(std::hypot(q.x(), q.y()), std::hypot(q.w(), q.z()));
  // 原RK4中间/终点的旋转距离均不超过每步|omega|dt；1rad域保留远离翻转的余量。
  if (b.time_error_s != 0 || tilt + a.uav.orientation_rad + 1.5L * std::sqrt(3.0L) * h > 1.0L) {
    r.reason = "vertical capture bound outside zero-time-ball upright RK4 domain"; return r;
  }
  const auto & p = a.parameters;
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto & foot : p.support_points_body_m) {centroid += foot / 4.0;}
  const long double lever = norm_up(centroid - p.r_bg_body_m);
  const long double horizontal = std::hypot(p.r_dc_deck_m.x(), p.r_dc_deck_m.y()) +
    .15L + norm_up(centroid - p.r_bc_body_m);
  const Eigen::Matrix3d rd = b.deck.orientation_deck_up_to_ned.normalized().toRotationMatrix();
  const long double deck_tilt = std::atan2(std::hypot(rd(2, 0), rd(2, 1)), std::abs(rd(2, 2)));
  const long double sideways = std::sin(std::min(std::acos(-1.0L) / 2,
    deck_tilt + b.deck_error.orientation_rad));
  const long double omega = norm_up(b.deck.angular_velocity_deck_radps) + b.deck_error.angular_velocity_radps;
  const long double low = p.gravity_mps2 - 30.0L / p.mass_kg, high = p.gravity_mps2;
  // 外扩原1e-8动力学残差及每步wire容差；不是放宽原候选或物理验收门。
  const long double arithmetic = 1e-9L + 2e-12L * (1 + std::abs(a.state.position_com_ned_m.z()) +
    std::abs(b.deck.position_ned_m.z()) + horizontal + lever);
  const long double velocity_allowance = steps * 1e-8L + std::max(std::abs(low), high) * steps * 1e-10L + arithmetic;
  const long double position_allowance = steps * (1 + h) * 1e-8L +
    (norm_up(a.state.velocity_com_ned_mps) + std::max(std::abs(low), high) * h) * steps * 1e-10L +
    16e-8L * (horizontal + lever) + arithmetic;
  const long double required = b.deck.position_ned_m.z() - b.deck_error.position_m -
    horizontal * sideways - .01L - lever - position_allowance;
  const long double terminal_v = b.deck.velocity_ned_mps.z() + b.deck_error.velocity_mps +
    .15L * sideways + .05L + omega * (horizontal + lever) + .20L * lever + velocity_allowance;
  const long double v_min = a.state.velocity_com_ned_mps.z() - a.uav.velocity_mps;
  const long double v0 = std::min(static_cast<long double>(a.state.velocity_com_ned_mps.z()) +
    a.uav.velocity_mps, terminal_v - low * h);
  const long double velocity_separation = v_min + low * h - terminal_v;
  long double reachable = a.state.position_com_ned_m.z() + a.uav.position_m + h * v0 + low * h * h / 2;
  long double budget = std::max(0.0L, terminal_v - v0 - low * h);
  // 原RK4四个加速度样本进一步独立放松；按早时刻分配速度预算给位置最大的LP顶点。
  constexpr long double fractions[4] = {0, .5L, .5L, 1};
  constexpr long double weights[4] = {1.0L / 6, 1.0L / 3, 1.0L / 3, 1.0L / 6};
  for (int stage = 0; stage < steps; ++stage) {
    for (int k = 0; k < 4; ++k) {
      const long double extra = std::min(budget, dt * weights[k] * (high - low));
      reachable += (h - (stage + fractions[k]) * dt) * extra; budget -= extra;
    }
  }
  reachable += position_allowance;
  if (!std::isfinite(static_cast<double>(required)) || !std::isfinite(static_cast<double>(terminal_v)) ||
    !std::isfinite(static_cast<double>(reachable)) || !std::isfinite(static_cast<double>(velocity_separation))) {
    r = {}; r.reason = "vertical capture arithmetic overflow"; return r;
  }
  r.applicable = true;
  r.required_position_lower_m = std::nextafter(static_cast<double>(required), -INFINITY);
  r.terminal_velocity_upper_mps = up(static_cast<double>(terminal_v));
  r.velocity_separation_lower_mps = std::nextafter(static_cast<double>(velocity_separation), -INFINITY);
  if (velocity_separation <= 0) {
    r.reachable_position_upper_m = up(static_cast<double>(reachable));
    r.separation_lower_m = std::nextafter(r.required_position_lower_m - r.reachable_position_upper_m, -INFINITY);
  }
  r.not_excluded = !(r.velocity_separation_lower_mps > 0 || r.separation_lower_m > 0);
  r.reason = r.not_excluded ? "vertical capture relaxation not excluded" : "necessary vertical capture reachability excluded";
  return r;
}

ContactTerminalCandidate::ContactTerminalCandidate(std::uint64_t epoch,
  ContactPredictionPurpose purpose, std::string expected_derived_proof_sha256)
: purpose_(offline_purpose(purpose)), expected_derived_proof_sha256_(std::move(expected_derived_proof_sha256)),
  guard_(epoch, ContactPredictionClock::kSynthetic, purpose_, expected_derived_proof_sha256_) {}
void ContactTerminalCandidate::clear() {witness_.reset(); solver_.reset();}
void ContactTerminalCandidate::reset(std::uint64_t epoch)
{
  guard_.reset(epoch, ContactPredictionClock::kSynthetic); clear(); diagnostics_.reset(); source_.reset(); highest_request_sequence_ = 0;
}

ContactTerminalEvaluation ContactTerminalCandidate::evaluate(const ContactTerminalCandidateInput & source)
{
  witness_.reset(); diagnostics_.reset(); const auto start = std::chrono::steady_clock::now();
  ContactTerminalEvaluation result;
  const auto reject = [&](ContactTerminalStatus status, const std::string & reason) {
      clear(); result.status = status; result.reason = reason;
      result.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      return result;
    };
  try {
    const auto in = source; const auto & req = in.request; const auto & seed = in.initial;
    const auto & packet = in.packet; const int n = TerminalNmpcSolver::active_horizon_steps(req);
    std::string reason;
    if ((contact_prediction_uses_simulation_source(purpose_) &&
      (req.trajectory.known_synthetic || req.trajectory.prediction_contract !=
      std::string("OFFLINE_SIMULATION_JOINT_DERIVED_ESTIMATED_NODES:") + expected_derived_proof_sha256_)) ||
      (purpose_ == ContactPredictionPurpose::kOfflineKnownSynthetic &&
      (!req.trajectory.known_synthetic || req.trajectory.prediction_contract != "EXACT_SYNTHETIC_NODES")))
    {return reject(ContactTerminalStatus::kInvalidInput, "trajectory contract differs from offline prediction purpose");}
    if (in.use_delayed_validated_history &&
      (req.initial_node_index != 1 || !in.reserve_constraint_margins)) {
      return reject(ContactTerminalStatus::kInvalidInput, "delayed validated history requires offset1 and explicit reservation");
    }
    if (in.extrapolate_reservation_increments && !in.reserve_constraint_margins) {
      return reject(ContactTerminalStatus::kInvalidInput, "increment extrapolation requires explicit margin reservation");
    }
    if (in.use_fixed_step_validated_refinement && !in.reserve_constraint_margins) {
      return reject(ContactTerminalStatus::kInvalidInput, "fixed-step validated refinement requires explicit margin reservation");
    }
    if (in.use_cold_gap_reservation && (!in.reserve_constraint_margins ||
      (req.variant != TerminalNmpcVariant::kCenterRelative && req.variant != TerminalNmpcVariant::kZeroOrderHoldPrediction) || req.initial_node_index != 0)) {
      return reject(ContactTerminalStatus::kInvalidInput, "cold gap reservation requires explicit Center or held-prediction offset0 reservation");
    }
#ifndef CONTACT_CANDIDATE_RESERVATION
    if (in.extrapolate_reservation_increments || in.use_delayed_validated_history || in.use_fixed_step_validated_refinement || in.use_cold_gap_reservation) {
      return reject(ContactTerminalStatus::kInvalidInput, "increment extrapolation or delayed history requires reservation build");
    }
#endif
    if (!numeric_domain() || !req.fixed_terminal_time_s || req.request_sequence <= highest_request_sequence_ ||
      !TerminalNmpcSolver::validate_request(req, &reason) || seed.clock != ContactPredictionClock::kSynthetic ||
      packet.clock != seed.clock || packet.position_frame != ContactPredictionFrame::kLocalNed ||
      seed.epoch != req.expected_epoch || packet.epoch != req.expected_epoch ||
      seed.expected_generation != guard_.generation() || seed.source_sequence != packet.sequence || packet.artifact_id != req.trajectory.provenance ||
      packet.origin_time_s != req.trajectory.source_time_s || seed.now_s != req.request_time_s ||
      seed.execution_anchor_time_s != seed.now_s || seed.interval_begin_s != seed.now_s || seed.interval_end_s != seed.now_s ||
      !state_same(seed.execution.state, req.x0) || !control_same(seed.execution.previous_control, req.previous_control) ||
      !parameters_same(seed.execution.parameters, req.parameters) || !nonnegative(in.thrust_error_n) ||
      !nonnegative(in.rate_error_radps) || in.points.size() < 2 || in.points.size() > ContactPredictionGuard::kMaximumPoints ||
      in.points.front().point_index != seed.point_index || in.points.front().time_s != req.request_time_s ||
      in.points.back().time_s != *req.fixed_terminal_time_s)
    {
      return reject(ContactTerminalStatus::kInvalidInput, "request/source/initial identity invalid: " + reason);
    }
    highest_request_sequence_ = req.request_sequence;
    // 同一私有不可变source可支持多个候选请求；标签/hash相同不能代替payload逐值相等。
    if (!source_ || !packet_same(packet, *source_)) {
      source_.reset();
      if (guard_.ingest(packet, seed.now_s, &reason) != ContactPredictionStatus::kAccepted) {
        return reject(ContactTerminalStatus::kPredictionRejected, reason);
      }
      source_ = packet;
    }
    std::vector<double> times;
    for (int k = 0; k <= n; ++k) {
      const int source_node = k + req.initial_node_index;
      const double t = req.trajectory.epoch_origin_s + req.trajectory.node_times_s[source_node]; times.push_back(t);
      const auto & node = req.trajectory.nodes[source_node];
      const auto point = std::find_if(in.points.begin(), in.points.end(), [t](const auto & p) {return p.time_s == t;});
      if ((k == 0 && t != seed.now_s) || (k == n && t != *req.fixed_terminal_time_s) ||
        point == in.points.end() || point->point_index >= packet.points.size() ||
        !node.desired_contact_position_deck_m.isZero(0) || !node.desired_contact_velocity_deck_mps.isZero(0))
      {
        return reject(ContactTerminalStatus::kInvalidInput, "coarse time/reference not present in dense source");
      }
      const auto & mean = packet.points[point->point_index].mean;
      if (packet.origin_time_s + mean.relative_time_s != t ||
        !ContactPredictionGuard::mean_matches_deck_node(packet.points[point->point_index], node, purpose_))
      {
        return reject(ContactTerminalStatus::kInvalidInput, "coarse prediction mean differs from canonical source");
      }
      auto use = seed; use.point_index = point->point_index; use.execution_anchor_time_s = t;
      use.interval_begin_s = k == n ? in.terminal_interval_begin_s : t; use.interval_end_s = t;
      const auto prepared = guard_.prepare(use);
      if (!prepared.contact_input) {return reject(ContactTerminalStatus::kPredictionRejected, prepared.reason);}
      if (k == n) {
        // 固定姿态的deck位置球沿normal有±rho两个成员；gap幅宽2rho不能放入原[0,.01]。
        if (purpose_ == ContactPredictionPurpose::kOfflineSimulationJoint &&
          prepared.contact_input->deck_error.position_m > 0.005)
        {
          return reject(ContactTerminalStatus::kUnreachable, "ROBUST_GAP_NECESSARY_SET_EMPTY");
        }
        result.reachability = screen(seed.execution, *prepared.contact_input, t - seed.now_s);
        if (!result.reachability.valid) {return reject(ContactTerminalStatus::kInvalidInput, result.reachability.reason);}
        if (!result.reachability.not_excluded) {return reject(ContactTerminalStatus::kUnreachable, "necessary capture reachability excluded");}
        result.vertical_reachability = screen_vertical(seed.execution, *prepared.contact_input, n);
        if (!result.vertical_reachability.valid) {return reject(ContactTerminalStatus::kInvalidInput, result.vertical_reachability.reason);}
        if (!result.vertical_reachability.not_excluded) {
          return reject(ContactTerminalStatus::kUnreachable, result.vertical_reachability.reason);
        }
      }
    }
    // 默认50ms仍每请求cold；显式策略只由原warm_eligible许可，失败迭代不保留。
    if (req.initial_node_index == 1 && !in.use_delayed_validated_history) {solver_.reset();}
    TerminalSolveResult solve;
#ifdef CONTACT_CANDIDATE_RESERVATION
    TerminalConstraintLowerBounds lower;
    if (in.use_cold_gap_reservation) {
      const auto seed_lower = ContactCandidateReservation::cold_gap_seed(req, packet, seed.execution, in.thrust_error_n, in.rate_error_radps);
      if (!seed_lower) {return reject(ContactTerminalStatus::kInvalidInput, "invalid noncertifying cold gap seed input");}
      // 当前seed始终重算；原warm_eligible自行决定合法相邻donor，不丢实际已验证history。
      lower = *seed_lower;
      const auto nonzero = [](double value) {return value != 0.0;};
      const bool seeded = std::any_of(lower.terminal.begin(), lower.terminal.end(), nonzero) ||
        std::any_of(lower.path.begin(), lower.path.end(), [&](const auto & row) {
          return std::any_of(row.begin(), row.end(), nonzero);});
      solve = seeded ? solver_.solve_with_lower_bounds(req, lower, false, in.use_fixed_step_nominal) :
        solver_.solve(req, in.use_fixed_step_nominal);
    } else
#endif
    {solve = solver_.solve(req, in.use_fixed_step_nominal);}
    diagnostics_ = solve; diagnostics_->candidate.reset();
    if (!solve.solver_called || solve.semantic_status != TerminalSolveStatus::kValidatedCandidate || !solve.candidate ||
      !solve.raw_backend_status || *solve.raw_backend_status != 0 || solve.active_steps != n ||
      solve.fixed_terminal_time_s != req.fixed_terminal_time_s || solve.candidate->active_steps != n)
    {
      return reject(ContactTerminalStatus::kSolverRejected, "actual solve rejected: " + solve.failure_reason);
    }
    const auto validated = TerminalNmpcSolver::validate_candidate_evidence(
      req, *solve.candidate, *solve.raw_backend_status, solve.kkt_residual_max, solve.elapsed_s);
    if (!validated.candidate) {return reject(ContactTerminalStatus::kSolverRejected, "same-request revalidation rejected: " + validated.failure_reason);}
    ContactCandidateRolloutRequest roll; roll.initial = seed; roll.points = in.points;
    roll.terminal_interval_begin_s = in.terminal_interval_begin_s;
    for (int k = 0; k < n; ++k) {roll.holds.push_back({times[k + 1], solve.candidate->u[k], in.thrust_error_n, in.rate_error_radps});}
    auto rollout = ContactCandidateRollout::build(guard_, roll);
#ifdef CONTACT_CANDIDATE_RESERVATION
    for (int iteration = 0; iteration < ContactCandidateReservation::kMaximumRefinements &&
      in.reserve_constraint_margins &&
      rollout.plan && rollout.coverage.valid &&
      (!rollout.coverage.path_feasible || !rollout.coverage.terminal_feasible); ++iteration)
    {
      const auto next = ContactCandidateReservation::advance(req, *solve.candidate, rollout, lower,
        in.extrapolate_reservation_increments);
      if (!next) {break;}
      lower = *next;
      auto attempts = std::move(solve.attempts);
      const double backend_elapsed = solve.backend_elapsed_s;
      const double solve_elapsed = solve.elapsed_s;
      solve = solver_.solve_with_lower_bounds(req, lower,
        in.use_delayed_validated_history || in.use_fixed_step_validated_refinement);
      solve.backend_elapsed_s += backend_elapsed;
      solve.elapsed_s += solve_elapsed;
      for (auto & attempt : solve.attempts) {attempt.cumulative_request_elapsed_s += solve_elapsed;}
      attempts.insert(attempts.end(), solve.attempts.begin(), solve.attempts.end());
      solve.attempts = std::move(attempts);
      diagnostics_ = solve; diagnostics_->candidate.reset();
      if (!solve.candidate || TerminalNmpcSolver::exceeds_offline_development_deadline(
          std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count())) {
        return reject(ContactTerminalStatus::kSolverRejected, "reserved solve rejected: " + solve.failure_reason);
      }
      for (int k = 0; k < n; ++k) {roll.holds[k].control = solve.candidate->u[k];}
      rollout = ContactCandidateRollout::build(guard_, roll);
    }
#endif
    if (!rollout.plan || !rollout.coverage.valid || !rollout.coverage.path_feasible || !rollout.coverage.terminal_feasible) {
      return reject(ContactTerminalStatus::kCoverageRejected, "complete robust coverage rejected: " + rollout.coverage.reason +
        " path=" + std::to_string(rollout.coverage.path_lower.minCoeff()) +
        " terminal=" + std::to_string(rollout.coverage.terminal_lower.minCoeff()));
    }
    witness_ = ContactTerminalWitness{seed, req, packet, std::move(solve), std::move(rollout), guard_.generation(),
      *req.fixed_terminal_time_s, purpose_, purpose_ == ContactPredictionPurpose::kOfflineSimulationJoint};
    result.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    if (TerminalNmpcSolver::exceeds_offline_development_deadline(result.elapsed_s)) {
      return reject(ContactTerminalStatus::kSolverRejected, "whole candidate evaluation exceeds offline 1s development deadline");
    }
    result.status = ContactTerminalStatus::kBound; return result;
  } catch (const std::exception & e) {return reject(ContactTerminalStatus::kInvalidInput, std::string("candidate evaluation exception: ") + e.what());}
}

const ContactTerminalWitness * ContactTerminalCandidate::view(const ContactTerminalContext & c)
{
  if (!witness_) {return nullptr;}
  const auto & w = *witness_;
  const auto & a = c.initial; const auto & b = w.initial;
  const auto & x = a.execution; const auto & y = b.execution;
  const auto error_same = [](const ContactRigidBodyErrorBounds & u, const ContactRigidBodyErrorBounds & v) {
      return u.position_m == v.position_m && u.velocity_mps == v.velocity_mps &&
             u.orientation_rad == v.orientation_rad && u.angular_velocity_radps == v.angular_velocity_radps;
    };
  const auto motion_same = [](const ContactMotionEnvelope & u, const ContactMotionEnvelope & v) {
      return u.speed_mps == v.speed_mps && u.acceleration_mps2 == v.acceleration_mps2 &&
             u.angular_speed_radps == v.angular_speed_radps && u.angular_acceleration_radps2 == v.angular_acceleration_radps2;
    };
  if (!numeric_domain() || w.purpose != purpose_ ||
    w.statistical_prediction_set_used != (purpose_ == ContactPredictionPurpose::kOfflineSimulationJoint) ||
    c.request_sequence != w.request.request_sequence || a.clock != b.clock || a.epoch != b.epoch || a.expected_generation != w.generation ||
    a.source_sequence != b.source_sequence || a.point_index != b.point_index || a.now_s != b.now_s ||
    a.execution_anchor_time_s != b.execution_anchor_time_s || a.interval_begin_s != b.interval_begin_s || a.interval_end_s != b.interval_end_s ||
    a.relative_clock_error_s != b.relative_clock_error_s || a.contact_time_error_s != b.contact_time_error_s ||
    c.terminal_time_s != w.terminal_time_s || !state_same(x.state, y.state) || !control_same(x.previous_control, y.previous_control) ||
    !parameters_same(x.parameters, y.parameters) || !error_same(x.uav, y.uav) || !motion_same(x.uav_motion, y.uav_motion) ||
    x.previous_thrust_error_n != y.previous_thrust_error_n || x.previous_rate_error_radps != y.previous_rate_error_radps ||
    x.time_error_s != y.time_error_s || c.thrust_error_n != w.rollout.plan->cells.front().left.execution.thrust_error_n ||
    c.rate_error_radps != w.rollout.plan->cells.front().left.execution.uav.angular_velocity_radps)
  {
    clear(); return nullptr;
  }
  return &*witness_;
}
}  // namespace aruco_precision_landing_cpp
