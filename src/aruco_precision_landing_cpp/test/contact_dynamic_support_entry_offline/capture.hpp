// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "contact_postcapture_evaluator.hpp"
#include "contact_window_interface_offline/window_safety.hpp"

namespace aruco_precision_landing_cpp::support_entry
{
/** @brief 逐接受半步记录 quiet 连续候选，假、缺值或非法时刻均清零。 */
struct Phase
{
  std::optional<double> since;

  void observe(double t, std::optional<bool> quiet)
  {
    if (!std::isfinite(t) || !quiet.value_or(false)) {
      since.reset();
    } else if (!since) {
      since = t;
    }
  }
};

/**
 * @brief 由同刻实际状态和已签发合成节点计算名义 50 ms 支撑请求。
 * @param now 绝对采用时刻（s），available 已签发预测的可用时刻（s）。
 * @param phase 仅记录已经接受的 quiet 证据，e 为当前原模型的力与状态导数。
 * @return 原盒/slew 内请求。非法数据或名义共同位移不可行时为空，无控制副作用。
 */
inline std::optional<TerminalNominalControl> request(
  double now, double available, const Phase & phase, const PostcaptureState & s,
  const TerminalNominalControl & old, const TerminalNominalControl & reference,
  const TerminalDeckNode & d, const TerminalNominalParameters & m,
  const PostcaptureParameters & c, const TerminalSyntheticDeckParameters & motion,
  const PostcaptureEvaluation & e)
{
  constexpr double h = .05, half_h2 = .5*h*h, interior = .0019;
  if (!s.contacted || available != 1001. || !std::isfinite(now) ||
    now < available || now >= 1002. || (!phase.since && now > 1001.9) ||
    !TerminalNominalModel::validate_state(s.physical) ||
    !TerminalNominalModel::validate_deck_node(d) || !e.derivative.allFinite()) {
    return std::nullopt;
  }
  const auto quiet = ContactPostcaptureEvaluator::sampled_quiet(true, e, m);
  if (!quiet.has_value()) {return std::nullopt;}
  const bool hold = phase.since.has_value() && *quiet;
  if ((!hold && now > 1001.9) || (phase.since && *phase.since > now)) {return std::nullopt;}
  const auto & x = s.physical;
  const auto & q = x.orientation_body_frd_to_ned;
  const auto & qd = d.orientation_deck_up_to_ned;
  const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d n = qd*z;
  const double alignment = n.dot(q * -z);
  if (!window_safety::feedback_alignment_safe(alignment)) {return std::nullopt;}
  const auto & w = s.omega_body_radps;
  const Eigen::Vector3d wd = qd*d.angular_velocity_deck_radps;
  const double t = now - 1000.;
  const double wr = motion.roll_angular_frequency_radps;
  const double wh = motion.heave_angular_frequency_radps;
  const Eigen::Vector3d ad = -motion.heave_amplitude_m*wh*wh*
    std::sin(wh*t+motion.heave_phase_rad)*z;
  const Eigen::Vector3d wdot_d(-motion.roll_amplitude_rad*wr*wr*
    std::sin(wr*t+motion.roll_phase_rad), 0., 0.);
  const Eigen::Vector3d nd = wd.cross(n);
  const Eigen::Vector3d ndd = wdot_d.cross(n)+wd.cross(nd);
  const Eigen::AngleAxisd error(q.conjugate()*qd*
    TerminalSyntheticDeckTrajectory::level_deck_orientation());
  const double lambda = hold ? .10 : .05;
  const Eigen::Vector3d target_alpha =
    2*error.angle()*error.axis()/(lambda*lambda)+2*(q.conjugate()*wd-w)/lambda;
  // 原导数减去旧伺服项后就是当前接触与陀螺力矩所致角加速度。
  const Eigen::Vector3d disturbance =
    e.derivative.tail<3>()-(old.body_rate_sp_frd_radps-w)/c.rate_time_constant_s;
  const auto rate = window_safety::project(old, {old.collective_thrust_n,
    w+c.rate_time_constant_s*(target_alpha-disturbance)});
  if (!rate) {return std::nullopt;}
  const Eigen::Vector3d alpha = disturbance+
    (rate->body_rate_sp_frd_radps-w)/c.rate_time_constant_s;
  const double common = n.dot(e.derivative.segment<3>(3)-ad)+
    2*nd.dot(x.velocity_com_ned_mps-d.velocity_ned_mps)+
    ndd.dot(x.position_com_ned_m-d.position_ned_m);
  Eigen::Vector4d predicted;
  for (int i=0; i<4; ++i) {
    if (std::abs(e.rho[i].x()) > m.deck_half_length_x_m ||
      std::abs(e.rho[i].y()) > m.deck_half_width_y_m) {return std::nullopt;}
    const Eigen::Vector3d arm = m.support_points_body_m[i]-m.r_bg_body_m;
    const double differential = n.dot(q*(alpha.cross(arm)+w.cross(w.cross(arm))))+
      2*nd.dot(q*w.cross(arm))+ndd.dot(q*arm);
    predicted[i] = e.rho[i].z()+h*e.relative_velocity[i].z()+half_h2*differential;
  }
  const double low = -interior-predicted.minCoeff();
  const double high = interior-predicted.maxCoeff();
  if (!predicted.allFinite() || !std::isfinite(common) || low > high) {return std::nullopt;}
  const double reference_shift = half_h2*(common+
    alignment*(reference.collective_thrust_n-old.collective_thrust_n)/m.mass_kg);
  // 原反馈作参考，净空目标提供正法力的名义工作点。
  const double target = std::clamp(.25*reference_shift+.75*(-.0001-predicted.mean()), low, high);
  const auto u = window_safety::project(old, {old.collective_thrust_n+
    (target/half_h2-common)*m.mass_kg/alignment, rate->body_rate_sp_frd_radps});
  if (!u) {return std::nullopt;}
  const double actual = half_h2*(common+alignment*(u->collective_thrust_n-old.collective_thrust_n)/m.mass_kg);
  if (actual < low || actual > high) {return std::nullopt;}
  return u;
}
}  // namespace aruco_precision_landing_cpp::support_entry
