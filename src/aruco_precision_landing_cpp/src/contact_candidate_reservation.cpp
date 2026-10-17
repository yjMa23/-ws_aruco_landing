// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "aruco_precision_landing_cpp/contact_candidate_reservation.hpp"
#include <algorithm>
#include <cmath>
namespace aruco_precision_landing_cpp
{
std::optional<TerminalConstraintLowerBounds> ContactCandidateReservation::cold_gap_seed(
  const TerminalSolveRequest & request, const ContactPredictionPacket & packet,
  const ContactUncertaintyInput & initial, double thrust_error_n, double rate_error_radps)
{
  const auto nonnegative = [](double x) {return std::isfinite(x) && x >= 0;};
  const auto & u = initial.uav; const auto & motion = initial.uav_motion; const auto & d = packet.deck_motion;
  if (!request.fixed_terminal_time_s ||
    (request.variant != TerminalNmpcVariant::kCenterRelative && request.variant != TerminalNmpcVariant::kZeroOrderHoldPrediction) || request.initial_node_index != 0 ||
    !TerminalNmpcSolver::validate_request(request) || packet.epoch != request.expected_epoch ||
    !std::isfinite(packet.origin_time_s) ||
    !nonnegative(thrust_error_n) || !nonnegative(rate_error_radps) || !nonnegative(u.position_m) ||
    !nonnegative(u.velocity_mps) || !nonnegative(u.orientation_rad) || u.orientation_rad > 3.14159265358979323846 ||
    !nonnegative(motion.speed_mps) || !nonnegative(motion.acceleration_mps2) ||
    !nonnegative(motion.angular_speed_radps) || !nonnegative(motion.angular_acceleration_radps2) ||
    !nonnegative(d.speed_mps) || !nonnegative(d.acceleration_mps2) ||
    !nonnegative(d.angular_speed_radps) || !nonnegative(d.angular_acceleration_radps2)) {return std::nullopt;}
  const int n = TerminalNmpcSolver::active_horizon_steps(request);
  const double tau = n * TerminalNominalModel::kNominalDtS;
  const double h = ContactCandidateRollout::kMaximumRefinedStepS;
  const double allowance = std::ceil(tau / h) * ContactCandidateRollout::kNumericalAllowance;
  const double theta = std::min(3.14159265358979323846, u.orientation_rad + rate_error_radps * tau + allowance);
  // 仅为cold搜索预留；最终实际candidate/完整coverage独立验证，不能消费这个估计作证书。
  const double acceleration = (thrust_error_n + (30.0 + thrust_error_n) * std::min(2.0, theta)) / request.parameters.mass_kg;
  const double position = u.position_m + u.velocity_mps * tau + .5 * acceleration * tau * tau + allowance * (1.0 + tau);
  const auto & held = request.trajectory.nodes.front();
  const Eigen::Vector3d normal = held.orientation_deck_up_to_ned * Eigen::Vector3d::UnitZ();
  TerminalConstraintLowerBounds lower;
  for (int foot = 0; foot < 4; ++foot) {
    const double arm = (request.parameters.support_points_body_m[foot] - request.parameters.r_bg_body_m).norm();
    double radius = 0.0, displacement = 0.0, normal_motion = 0.0; bool present = false, rotating = false;
    for (const auto & point : packet.points) {
      if (!std::isfinite(point.mean.relative_time_s)) {return std::nullopt;}
      const double time = packet.origin_time_s + point.mean.relative_time_s;
      if (time < request.request_time_s || time > *request.fixed_terminal_time_s) {continue;}
      if (!point.mean.position_ned_m.allFinite() || !nonnegative(point.error.position_ned_m) ||
        !point.mean.angular_velocity_ned_radps.allFinite() || !nonnegative(point.error.angular_velocity_ned_radps) ||
        !nonnegative(point.error.orientation_rad) || point.error.orientation_rad > 3.14159265358979323846) {return std::nullopt;}
      present = true;
      rotating = rotating || point.mean.angular_velocity_ned_radps.norm() > point.error.angular_velocity_ned_radps;
      normal_motion = std::max(normal_motion, std::abs(normal.dot(point.mean.position_ned_m - held.position_ned_m)));
      const double rho = (request.x0.position_com_ned_m - point.mean.position_ned_m).norm() + arm + motion.speed_mps * tau;
      radius = std::max(radius, rho);
      displacement = std::max(displacement, position + point.error.position_ned_m +
        2.0 * std::sin(theta * .5) * arm + 2.0 * std::sin(point.error.orientation_rad * .5) * rho);
    }
    if (!present) {return std::nullopt;}
    // 无可分辨旋转且mean法向平移超出误差尺度时，沿用原无附加预留入口，避免改变其冷启动语义。
    if (request.variant == TerminalNmpcVariant::kZeroOrderHoldPrediction && normal_motion > displacement && !rotating) {continue;}
    const double speed = motion.speed_mps + d.speed_mps + motion.angular_speed_radps * arm;
    const double curvature = (d.angular_acceleration_radps2 + d.angular_speed_radps * d.angular_speed_radps) * (radius + speed * h * .5) +
      2.0 * d.angular_speed_radps * speed + motion.acceleration_mps2 + d.acceleration_mps2 +
      (motion.angular_acceleration_radps2 + motion.angular_speed_radps * motion.angular_speed_radps) * arm;
    for (int k = 0; k < n; ++k) {lower.path[k][5 * foot] = (displacement + curvature * h * h / 8.0) / .2 + kPositiveReserve;}
    // mean法向平移超过原误差尺度时，不把它误作对称held-frame terminal误差；仍由实际coverage收紧。
    if (request.variant == TerminalNmpcVariant::kCenterRelative || normal_motion <= displacement) {
      lower.terminal[5 * foot] = displacement / .2 + kPositiveReserve;
      lower.terminal[20 + foot] = displacement / .01 + kPositiveReserve;
    }
    if (!std::isfinite(lower.path[0][5 * foot]) || lower.path[0][5 * foot] > 1e12 ||
      !std::isfinite(lower.terminal[20 + foot]) || lower.terminal[20 + foot] > 1e12) {return std::nullopt;}
  }
  return lower;
}
std::optional<TerminalConstraintLowerBounds> ContactCandidateReservation::advance(
  const TerminalSolveRequest & request, const TerminalNmpcCandidate & candidate,
  const ContactCandidateRolloutResult & rollout, const TerminalConstraintLowerBounds & current,
  bool extrapolate)
{
  const int n = TerminalNmpcSolver::active_horizon_steps(request);
  if (!request.fixed_terminal_time_s ||
    n == 0 || candidate.active_steps != n || !rollout.plan || !rollout.coverage.valid ||
    rollout.plan->cells.size() != rollout.coverage.cells.size() ||
    !rollout.coverage.terminal_lower.allFinite()) {return std::nullopt;}
  std::array<Eigen::Matrix<double, 39, 1>, 20> per_hold;
  for (auto & h : per_hold) {h.setConstant(std::numeric_limits<double>::infinity());}
  for (std::size_t k = 0; k < rollout.plan->cells.size(); ++k) {
    const auto hold = rollout.plan->cells[k].hold_sequence;
    const auto & h = rollout.coverage.cells[k].path_lower;
    if (hold == 0 || hold > static_cast<unsigned>(n) || !h.allFinite()) {return std::nullopt;}
    per_hold[hold - 1] = per_hold[hold - 1].cwiseMin(h);
  }
  auto next = current;
  const auto reserve = [extrapolate](double old, double nominal, double covered) -> double {
      if (!std::isfinite(old) || old < 0 || !std::isfinite(nominal) || !std::isfinite(covered)) {return NAN;}
      const double next = std::max(old, std::max(0.0, nominal - covered + kPositiveReserve));
      // 为下一真实候选留出一次已观察增量；不将其视为全域变化界或可行证明。
      return extrapolate && old > 0 ? next + std::max(next - old, 0.0) : next;
    };
  for (int k = 0; k < n; ++k) {
    Eigen::Matrix<double, 39, 1> nominal;
    // 扣量须用实际OCP的held节点；外coverage仍由完整当前forecast独立评价。
    const int source_node = request.initial_node_index +
      (request.variant == TerminalNmpcVariant::kZeroOrderHoldPrediction ? 0 : k);
    if (!per_hold[k].allFinite() || !TerminalNominalModel::path_margins(candidate.z[k].state,
      candidate.z[k].previous_control, candidate.u[k], request.trajectory.nodes[source_node], request.parameters, &nominal))
    {return std::nullopt;}
    for (int j = 0; j < 39; ++j) {
      // 入口纯状态不可由当前控制改变；已有足够coverage时不再外推跨hold扣量制造矛盾。
      const bool fixed_resolved = k == 0 && (j < 20 || j >= 36) && per_hold[k][j] > kPositiveReserve;
      next.path[k][j] = fixed_resolved ? current.path[k][j] : reserve(current.path[k][j], nominal[j], per_hold[k][j]);
      if (!std::isfinite(next.path[k][j]) || next.path[k][j] < 0 || next.path[k][j] > 1e12) {return std::nullopt;}
    }
  }
  Eigen::Matrix<double, 42, 1> nominal;
  const int terminal_node = request.initial_node_index +
    (request.variant == TerminalNmpcVariant::kZeroOrderHoldPrediction ? 0 : n);
  if (!TerminalNmpcSolver::variant_terminal_margins(candidate.z[n].state, candidate.z[n].previous_control,
    request.trajectory.nodes[terminal_node], request.parameters, request.variant, &nominal)) {return std::nullopt;}
  for (int j = 0; j < 42; ++j) {
    // 消融移除了这两个决策约束；不能靠预留把真实姿态约束重新加入。
    if (request.variant == TerminalNmpcVariant::kNoTerminalAttitude && (j == 37 || j == 38)) {
      if (!std::isfinite(current.terminal[j]) || current.terminal[j] < 0 || current.terminal[j] > 1e12) {return std::nullopt;}
      continue;
    }
    next.terminal[j] = reserve(current.terminal[j], nominal[j], rollout.coverage.terminal_lower[j]);
    if (!std::isfinite(next.terminal[j]) || next.terminal[j] > 1e12) {return std::nullopt;}
  }
  return next;
}
}  // namespace aruco_precision_landing_cpp
