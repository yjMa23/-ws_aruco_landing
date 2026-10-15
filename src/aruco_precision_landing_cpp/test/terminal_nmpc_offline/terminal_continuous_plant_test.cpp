// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <limits>

#include "terminal_continuous_plant.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
using Plant = TerminalContinuousPlant;

TerminalNominalControl hover(const TerminalNominalParameters & p)
{
  TerminalNominalControl u;
  u.collective_thrust_n = p.mass_kg * p.gravity_mps2;
  return u;
}

TerminalNominalState state_fixture()
{
  TerminalNominalState x;
  x.position_com_ned_m = {0.15, -0.05, -0.3};
  x.velocity_com_ned_mps = {0.2, -0.1, 0.05};
  x.orientation_body_frd_to_ned = Eigen::Quaterniond(
    Eigen::AngleAxisd(0.17, Eigen::Vector3d{1.0, 2.0, -0.5}.normalized()));
  return x;
}

TerminalSyntheticDeckParameters motion_fixture()
{
  TerminalSyntheticDeckParameters m;
  m.motion = TerminalSyntheticDeckMotion::kCombined;
  m.origin_ned_m = {0.12, -0.04, 0.01};
  m.translation_velocity_ned_mps = {0.10, -0.03, 0.0};
  m.heave_amplitude_m = 0.01; m.heave_angular_frequency_radps = 0.5; m.heave_phase_rad = 0.15;
  m.roll_amplitude_rad = 0.02617993877991494;
  m.roll_angular_frequency_radps = 0.45; m.roll_phase_rad = 0.1;
  m.pitch_amplitude_rad = 0.017453292519943295;
  m.pitch_angular_frequency_radps = 0.35; m.pitch_phase_rad = -0.15;
  return m;
}

double attitude_distance(const TerminalNominalState & a, const TerminalNominalState & b)
{
  // 系数符号不变距离是小角度稳定的旋转误差，不用acos(1-eps)。
  const auto qa = a.orientation_body_frd_to_ned.normalized().coeffs();
  const auto qb = b.orientation_body_frd_to_ned.normalized().coeffs();
  return 4.0 * std::asin(std::min(1.0, std::min((qa - qb).norm(), (qa + qb).norm()) * 0.5));
}

double state_error(const TerminalNominalState & a, const TerminalNominalState & b)
{
  return std::max({(a.position_com_ned_m - b.position_com_ned_m).cwiseAbs().maxCoeff(),
    (a.velocity_com_ned_mps - b.velocity_com_ned_mps).cwiseAbs().maxCoeff(), attitude_distance(a, b)});
}

TerminalNominalState integrated(
  TerminalNominalState x, const TerminalNominalControl & u,
  const TerminalNominalParameters & p, double dt, int count, bool exact = false)
{
  for (int k = 0; k < count; ++k) {
    TerminalNominalState next;
    std::string reason;
    const bool ok = exact ? Plant::exact_zoh(x, u, p, dt, &next, &reason) :
      Plant::step(x, u, p, dt, &next, &reason);
    EXPECT_TRUE(ok) << reason;
    if (!ok) {return x;}
    x = next;
  }
  return x;
}

void expect_same_state(const TerminalNominalState & a, const TerminalNominalState & b)
{
  EXPECT_EQ(a.position_com_ned_m, b.position_com_ned_m);
  EXPECT_EQ(a.velocity_com_ned_mps, b.velocity_com_ned_mps);
  EXPECT_EQ(a.orientation_body_frd_to_ned.coeffs(), b.orientation_body_frd_to_ned.coeffs());
}

TEST(TerminalContinuousPlantTest, HoverAndFreeFallMatchAnalyticMotion)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x; x.position_com_ned_m = {0.2, -0.1, -1.0};
  x.velocity_com_ned_mps = {0.3, -0.2, 0.1};
  for (const double thrust : {0.0, p.mass_kg * p.gravity_mps2}) {
    auto u = hover(p); u.collective_thrust_n = thrust;
    TerminalNominalState actual, exact;
    ASSERT_TRUE(Plant::step(x, u, p, 0.005, &actual));
    ASSERT_TRUE(Plant::exact_zoh(x, u, p, 0.05, &exact));
    for (const auto & item : {std::make_pair(actual, 0.005), std::make_pair(exact, 0.05)}) {
      const Eigen::Vector3d a{0.0, 0.0, p.gravity_mps2 - thrust / p.mass_kg};
      EXPECT_LE((item.first.position_com_ned_m - x.position_com_ned_m -
        item.second * x.velocity_com_ned_mps - 0.5 * item.second * item.second * a).norm(), 1e-12);
      EXPECT_LE((item.first.velocity_com_ned_mps - x.velocity_com_ned_mps - item.second * a).norm(), 1e-12);
      EXPECT_LE(attitude_distance(item.first, x), 1e-12);
    }
  }
}

TEST(TerminalContinuousPlantTest, ThreeAxisRateUsesRightHamiltonExponential)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  const auto x = state_fixture(); auto u = hover(p); u.body_rate_sp_frd_radps = {1.5, -1.5, 1.5};
  TerminalNominalState result;
  ASSERT_TRUE(Plant::exact_zoh(x, u, p, 0.05, &result));
  auto expected = x;
  const auto w = u.body_rate_sp_frd_radps;
  expected.orientation_body_frd_to_ned = x.orientation_body_frd_to_ned *
    Eigen::Quaterniond(Eigen::AngleAxisd(w.norm() * 0.05, w.normalized()));
  EXPECT_LE(attitude_distance(result, expected), 1e-12);
  const auto actual = integrated(x, u, p, 0.005, 10);
  EXPECT_LE(state_error(actual, result), 1e-9);
  EXPECT_NEAR(actual.orientation_body_frd_to_ned.norm(), 1.0, 1e-12);
  // 在冻结最大角度0.13下20项的解析截断远小于浮点对照预算，明确输出而非经验推断。
  long double tail = std::exp(0.13L);
  for (int k = 1; k <= 20; ++k) {tail *= 0.13L / k;}
  const long double v_tail = 20.0L * 0.05L * tail / 21.0L;
  const long double p_tail = 20.0L * 0.05L * 0.05L * tail / (21.0L * 22.0L);
  std::cout << std::setprecision(21) << "ZOH_ANALYTIC_TAIL velocity=" << v_tail << " position=" << p_tail << '\n';
  EXPECT_LT(v_tail, 1e-10L); EXPECT_LT(p_tail, 1e-10L);
}

TEST(TerminalContinuousPlantTest, QuaternionSignPreservesPlantAndEvaluation)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  auto x = state_fixture(), minus = x; minus.orientation_body_frd_to_ned.coeffs() *= -1.0;
  auto u = hover(p); u.body_rate_sp_frd_radps = {0.3, -0.2, 0.4};
  for (const bool exact : {false, true}) {
    const auto a = integrated(x, u, p, 0.005, 10, exact);
    const auto b = integrated(minus, u, p, 0.005, 10, exact);
    EXPECT_LE(state_error(a, b), 1e-12);
    EXPECT_LE((a.orientation_body_frd_to_ned.coeffs() + b.orientation_body_frd_to_ned.coeffs()).norm(), 1e-12);
  }
  TerminalContinuousEvaluation a, b;
  ASSERT_TRUE(Plant::evaluate(x, u, u, p, motion_fixture(), 0.3, &a));
  ASSERT_TRUE(Plant::evaluate(minus, u, u, p, motion_fixture(), 0.3, &b));
  for (std::size_t i = 0; i < 39; ++i) {EXPECT_NEAR(a.path_margins[i], b.path_margins[i], 1e-12);}
  for (std::size_t i = 0; i < 42; ++i) {EXPECT_NEAR(a.terminal_margins[i], b.terminal_margins[i], 1e-12);}
}

TEST(TerminalContinuousPlantTest, FourthOrderAndFrozenFineReplayAgree)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  const auto x = state_fixture(); auto u = hover(p); u.body_rate_sp_frd_radps = {1.2, -0.9, 0.7};
  const auto exact = integrated(x, u, p, 0.05, 20, true);
  const auto coarse = integrated(x, u, p, 0.02, 50);
  const auto medium = integrated(x, u, p, 0.01, 100);
  const auto fine = integrated(x, u, p, 0.005, 200);
  const auto replay = integrated(x, u, p, 0.0025, 400);
  const double ec = state_error(coarse, exact), em = state_error(medium, exact), ef = state_error(fine, exact);
  EXPECT_GT(ec / em, 8.0); EXPECT_GT(em / ef, 8.0);
  EXPECT_LE(state_error(fine, replay), 1e-9); EXPECT_LE(state_error(fine, exact), 1e-9);
  // 同一20段命令的共有时刻也比较，控制序列不会因更换plant步长而重求解。
  auto a = x, b = x, reference = x;
  for (int cycle = 0; cycle < 20; ++cycle) {
    u.collective_thrust_n = 14.0 + 0.2 * cycle;
    u.body_rate_sp_frd_radps = {0.3 * std::cos(cycle), 0.2 * std::sin(cycle), 0.1};
    for (int sub = 0; sub < 10; ++sub) {
      a = integrated(a, u, p, 0.005, 1); b = integrated(b, u, p, 0.0025, 2);
      reference = integrated(reference, u, p, 0.005, 1, true);
      EXPECT_LE(state_error(a, b), 1e-9); EXPECT_LE(state_error(a, reference), 1e-10);
    }
  }
}

TEST(TerminalContinuousPlantTest, RhsAndSingleStepAgreeWithFrozenModel)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  const auto x = state_fixture(); auto u = hover(p); u.body_rate_sp_frd_radps = {0.4, -0.3, 0.2};
  TerminalNominalState a, b;
  ASSERT_TRUE(Plant::step(x, u, p, 0.05, &a));
  ASSERT_TRUE(TerminalNominalModel::rk4_step(x, u, p, 0.05, &b));
  EXPECT_LE(state_error(a, b), 1e-12);
  // 非常小的独立步和原continuous derivative作对照；只是数学对照，不供plant调用。
  TerminalNominalDerivative d;
  ASSERT_TRUE(TerminalNominalModel::continuous_dynamics(x, u, p, &d));
  ASSERT_TRUE(Plant::step(x, u, p, 1e-7, &a));
  EXPECT_LE(((a.velocity_com_ned_mps - x.velocity_com_ned_mps) / 1e-7 - d.velocity_dot_ned_mps2).norm(), 1e-6);
}

TEST(TerminalContinuousPlantTest, AnalyticDeckAndAllMarginsAgreeIndependently)
{
  auto p = TerminalNominalModel::synthetic_development_parameters(); p.r_dc_deck_m = {0.1, -0.2, 0.0};
  const auto x = state_fixture(); auto u = hover(p); u.body_rate_sp_frd_radps = {0.25, -0.15, 0.1};
  auto previous = u; previous.collective_thrust_n -= 0.7; previous.body_rate_sp_frd_radps.x() -= 0.03;
  auto motion = motion_fixture();
  for (const auto id : {TerminalSyntheticDeckMotion::kStatic, TerminalSyntheticDeckMotion::kConstantTranslation,
    TerminalSyntheticDeckMotion::kHeave, TerminalSyntheticDeckMotion::kRollPitch, TerminalSyntheticDeckMotion::kCombined})
  {
    motion.motion = id;
    for (const double t : {0.0, 0.31, 1.0}) {
      TerminalContinuousEvaluation out;
      ASSERT_TRUE(Plant::evaluate(x, u, previous, p, motion, t, &out));
      const auto trajectory = TerminalSyntheticDeckTrajectory::generate(motion, t, 1, 1000.0, "independent-test");
      const auto & deck = trajectory.nodes.front();
      EXPECT_LE((out.deck.position_ned_m - deck.position_ned_m).norm(), 1e-9);
      EXPECT_LE((out.deck.velocity_ned_mps - deck.velocity_ned_mps).norm(), 1e-9);
      EXPECT_LE((out.deck.orientation_deck_up_to_ned.toRotationMatrix() - deck.orientation_deck_up_to_ned.toRotationMatrix()).norm(), 1e-9);
      EXPECT_LE((out.deck.angular_velocity_deck_radps - deck.angular_velocity_deck_radps).norm(), 1e-9);
      const auto contact = TerminalNominalModel::contact_output(x, u, deck, p);
      ASSERT_TRUE(contact.valid);
      EXPECT_LE((out.position_error_deck_m - contact.output.position_error_deck_m).norm(), 1e-9);
      EXPECT_LE((out.velocity_error_deck_mps - contact.output.inertial_relative_velocity_deck_mps).norm(), 1e-9);
      EXPECT_LE((out.attitude_error_rad - contact.output.attitude_error_rad).norm(), 1e-9);
      EXPECT_LE((out.angular_rate_error_deck_radps - contact.output.angular_rate_error_deck_radps).norm(), 1e-9);
      Eigen::Matrix<double, 39, 1> path; Eigen::Matrix<double, 42, 1> terminal;
      ASSERT_TRUE(TerminalNominalModel::path_margins(x, previous, u, deck, p, &path));
      ASSERT_TRUE(TerminalNominalModel::terminal_margins(x, u, deck, p, &terminal));
      for (std::size_t j = 0; j < 39; ++j) {EXPECT_NEAR(out.path_margins[j], path(j), 1e-9) << j;}
      for (std::size_t j = 0; j < 42; ++j) {EXPECT_NEAR(out.terminal_margins[j], terminal(j), 1e-9) << j;}
      TerminalImpactOutput impact;
      ASSERT_TRUE(TerminalNominalModel::impact_output(x, u, deck, p, &impact));
      EXPECT_NEAR(out.normal_center_speed_mps, impact.signed_normal_velocity_mps, 1e-9);
      EXPECT_NEAR(out.smooth_impulse_ns, impact.smooth_normal_impulse_ns, 1e-9);
      EXPECT_NEAR(out.smooth_energy_j, impact.smooth_incident_energy_j, 1e-9);
      EXPECT_NEAR(out.smooth_separating_speed_mps, impact.smooth_separating_speed_mps, 1e-9);
      EXPECT_NEAR(out.raw_impulse_ns, impact.raw_normal_impulse_ns, 1e-9);
      EXPECT_NEAR(out.raw_energy_j, impact.raw_incident_energy_j, 1e-9);
      EXPECT_NEAR(out.raw_separating_speed_mps, impact.raw_separating_speed_mps, 1e-9);
    }
  }
}

TEST(TerminalContinuousPlantTest, NonzeroLeverArmsAndGapDerivativeIncludeDeckRotation)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  const auto x = state_fixture(); auto u = hover(p); u.body_rate_sp_frd_radps = {0.3, -0.2, 0.4};
  const auto m = motion_fixture(); const double t = 0.3, delta = 1e-6;
  const auto middle = integrated(x, u, p, delta, 1, true);
  const auto right = integrated(middle, u, p, delta, 1, true);
  TerminalContinuousEvaluation a, b, c;
  ASSERT_TRUE(Plant::evaluate(x, u, u, p, m, t, &a));
  ASSERT_TRUE(Plant::evaluate(middle, u, u, p, m, t + delta, &b));
  ASSERT_TRUE(Plant::evaluate(right, u, u, p, m, t + 2 * delta, &c));
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR((c.gap_m[i] - a.gap_m[i]) / (2 * delta), b.normal_speed_mps[i], 1e-9);
  }
  const auto rd = a.deck.orientation_deck_up_to_ned.toRotationMatrix();
  const auto rb = x.orientation_body_frd_to_ned.toRotationMatrix();
  const auto arm = p.r_bc_body_m - p.r_bg_body_m;
  const Eigen::Vector3d expected = rd.transpose() *
    (x.velocity_com_ned_mps + rb * u.body_rate_sp_frd_radps.cross(arm) - a.deck.velocity_ned_mps);
  EXPECT_LE((a.velocity_error_deck_mps - expected).norm(), 1e-12);
  const Eigen::Matrix3d derivative = (c.deck.orientation_deck_up_to_ned.toRotationMatrix() -
    a.deck.orientation_deck_up_to_ned.toRotationMatrix()) / (2 * delta);
  Eigen::Matrix3d skew; const auto omega = b.deck.angular_velocity_deck_radps;
  skew << 0.0, -omega.z(), omega.y(), omega.z(), 0.0, -omega.x(), -omega.y(), omega.x(), 0.0;
  EXPECT_LE((derivative - b.deck.orientation_deck_up_to_ned.toRotationMatrix() * skew).norm(), 1e-9);
}

TEST(TerminalContinuousPlantTest, ActualViolationsAndSlewAreNotClipped)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x; x.position_com_ned_m = {0.02, -0.01, -0.187};
  auto u = hover(p), previous = u; u.collective_thrust_n = 31.0; u.body_rate_sp_frd_radps.x() = 0.2;
  TerminalContinuousEvaluation out;
  ASSERT_TRUE(Plant::evaluate(x, u, previous, p, {}, 0.0, &out));
  EXPECT_LT(*std::min_element(out.gap_m.begin(), out.gap_m.end()), 0.0);
  EXPECT_LT(out.path_margins[21], 0.0); EXPECT_LT(out.path_margins[28], 0.0);
  EXPECT_LT(out.path_margins[30], 0.0);
  EXPECT_LT(out.terminal_margins[0], 0.0);
  ASSERT_TRUE(Plant::evaluate(x, previous, previous, p, {}, 0.0, &out));
  EXPECT_DOUBLE_EQ(out.path_margins[28], 1.0);
}

TEST(TerminalContinuousPlantTest, IntervalBoundsCoverInteriorRawCoordinates)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  const auto x = state_fixture(); auto u = hover(p); u.body_rate_sp_frd_radps = {0.5, -0.4, 0.3};
  const auto m = motion_fixture(); const double h = 0.005, t = 0.31;
  const auto right = integrated(x, u, p, h, 1, true);
  std::array<double, 20> bounds;
  ASSERT_TRUE(Plant::interval_lower_bounds(x, right, u, p, m, t, h, &bounds));
  for (int k = 0; k <= 10; ++k) {
    const double offset = h * k / 10;
    const auto actual = k == 0 ? x : integrated(x, u, p, offset, 1, true);
    TerminalContinuousEvaluation eval;
    ASSERT_TRUE(Plant::evaluate(actual, u, u, p, m, t + offset, &eval));
    for (std::size_t i = 0; i < 20; ++i) {
      const double scale = i % 5 == 0 ? 0.2 : 1.2;
      EXPECT_LE(bounds[i], eval.path_margins[i] * scale);
    }
  }
}

TEST(TerminalContinuousPlantTest, SeparatingCenterHasNoRawAttractiveImpulse)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x; x.position_com_ned_m = {0.02, -0.01, -0.25};
  x.velocity_com_ned_mps = {0.0, 0.0, -0.1};
  const auto u = hover(p); TerminalContinuousEvaluation out;
  ASSERT_TRUE(Plant::evaluate(x, u, u, p, {}, 0.0, &out));
  EXPECT_NEAR(out.normal_center_speed_mps, 0.1, 1e-12);
  EXPECT_DOUBLE_EQ(out.raw_impulse_ns, 0.0); EXPECT_DOUBLE_EQ(out.raw_energy_j, 0.0);
  EXPECT_NEAR(out.raw_separating_speed_mps, 0.1, 1e-12);
  EXPECT_GT(out.smooth_impulse_ns, 0.0); EXPECT_GT(out.smooth_energy_j, 0.0);
  EXPECT_LT(out.terminal_margins[41], 0.0);
}

TEST(TerminalContinuousPlantTest, PositiveSamplesCanHaveUnresolvedInterval)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState x; x.position_com_ned_m = {0.02, -0.01, -0.197 - 1e-7};
  const auto u = hover(p); const auto right = integrated(x, u, p, 0.005, 1, true);
  TerminalContinuousEvaluation eval; std::array<double, 20> bounds;
  ASSERT_TRUE(Plant::evaluate(x, u, u, p, {}, 0.0, &eval));
  ASSERT_TRUE(Plant::interval_lower_bounds(x, right, u, p, {}, 0.0, 0.005, &bounds));
  EXPECT_GT(eval.gap_m[0], 0.0); EXPECT_LT(bounds[0], 0.0);
}

TEST(TerminalContinuousPlantTest, InvalidInputsAndOverflowLeaveAllOutputsUnchanged)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  const auto x = state_fixture(); const auto u = hover(p);
  TerminalNominalState sentinel = x; sentinel.position_com_ned_m.x() = 123.0;
  for (const double dt : {0.0, -0.005, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::max()}) {
    auto output = sentinel;
    EXPECT_FALSE(Plant::step(x, u, p, dt, &output)); expect_same_state(output, sentinel);
    EXPECT_FALSE(Plant::exact_zoh(x, u, p, dt, &output)); expect_same_state(output, sentinel);
  }
  auto bad_x = x; bad_x.orientation_body_frd_to_ned.coeffs().setZero();
  auto output = sentinel; EXPECT_FALSE(Plant::step(bad_x, u, p, 0.005, &output)); expect_same_state(output, sentinel);
  auto bad_p = p; bad_p.mass_kg = 0.0;
  EXPECT_FALSE(Plant::exact_zoh(x, u, bad_p, 0.005, &output)); expect_same_state(output, sentinel);
  bad_p = p; bad_p.inertia_com_body_kgm2(0, 0) = -0.1;
  EXPECT_FALSE(Plant::step(x, u, bad_p, 0.005, &output)); expect_same_state(output, sentinel);
  auto bad_u = u; bad_u.body_rate_sp_frd_radps.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(Plant::step(x, bad_u, p, 0.005, &output)); expect_same_state(output, sentinel);
  auto large_u = u; large_u.body_rate_sp_frd_radps = {1.5, 1.5, 1.5};
  EXPECT_FALSE(Plant::exact_zoh(x, large_u, p, 0.1, &output)); expect_same_state(output, sentinel);
  TerminalContinuousEvaluation eval; eval.path_margins.fill(123.0); eval.terminal_margins.fill(456.0);
  auto motion = motion_fixture(); motion.roll_phase_rad = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(Plant::evaluate(x, u, u, p, motion, 0.0, &eval));
  motion = motion_fixture();
  EXPECT_FALSE(Plant::evaluate(x, u, u, p, motion, -1.0, &eval));
  EXPECT_FALSE(Plant::evaluate(x, u, bad_u, p, motion, 0.0, &eval));
  motion.origin_ned_m.x() = 1e308;
  EXPECT_FALSE(Plant::evaluate(x, u, u, p, motion, 0.0, &eval));
  for (double v : eval.path_margins) {EXPECT_DOUBLE_EQ(v, 123.0);}
  for (double v : eval.terminal_margins) {EXPECT_DOUBLE_EQ(v, 456.0);}
  std::array<double, 20> bounds; bounds.fill(789.0);
  EXPECT_FALSE(Plant::interval_lower_bounds(x, x, u, p, {}, -1.0, 0.005, &bounds));
  for (double v : bounds) {EXPECT_DOUBLE_EQ(v, 789.0);}
  EXPECT_FALSE(Plant::step(x, u, p, 0.005, nullptr));
  EXPECT_FALSE(Plant::exact_zoh(x, u, p, 0.005, nullptr));
  EXPECT_FALSE(Plant::evaluate(x, u, u, p, {}, 0.0, nullptr));
  EXPECT_FALSE(Plant::interval_lower_bounds(x, x, u, p, {}, 0.0, 0.005, nullptr));
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
