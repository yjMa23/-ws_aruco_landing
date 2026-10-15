// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "aruco_precision_landing_cpp/contact_uncertainty_tightening.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
ContactUncertaintyInput fixture()
{
  ContactUncertaintyInput i;
  i.parameters = TerminalNominalModel::synthetic_development_parameters();
  i.state.position_com_ned_m = {0.02, -0.01, -0.202};
  i.control.collective_thrust_n = i.parameters.mass_kg * i.parameters.gravity_mps2;
  i.previous_control = i.control;
  i.deck.orientation_deck_up_to_ned = Eigen::Quaterniond{0.0, 1.0, 0.0, 0.0};
  i.uav_motion = {5.0, 20.0, 3.0, 4.0};
  i.deck_motion = {5.0, 2.0, 3.0, 1.0};
  return i;
}

void rejected(const ContactUncertaintyInput & i)
{
  const auto r = ContactUncertaintyTightening::evaluate(i);
  EXPECT_FALSE(r.valid); EXPECT_FALSE(r.feasible); EXPECT_FALSE(r.failure_reason.empty());
  EXPECT_TRUE(r.path_lower.array().isNaN().all());
  EXPECT_TRUE(r.terminal_lower.array().isNaN().all());
}

TEST(ContactUncertaintyTightening, ZeroSetRestoresAllNominalMargins)
{
  auto i = fixture();
  for (int k = 0; k < 20; ++k) {
    i.state.orientation_body_frd_to_ned = Eigen::Quaterniond(
      Eigen::AngleAxisd(0.001 * k, Eigen::Vector3d{1, 2, 3}.normalized()));
    i.state.velocity_com_ned_mps = {0.001 * k, -0.002 * k, 0.0005 * k};
    i.control.body_rate_sp_frd_radps = {0.001 * k, 0.0015 * k, -0.0002 * k};
    Eigen::Matrix<double, 39, 1> path; Eigen::Matrix<double, 42, 1> terminal;
    ASSERT_TRUE(TerminalNominalModel::path_margins(
      i.state, i.previous_control, i.control, i.deck, i.parameters, &path));
    ASSERT_TRUE(TerminalNominalModel::terminal_margins(
      i.state, i.control, i.deck, i.parameters, &terminal));
    const auto r = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(r.valid);
    EXPECT_LT((r.path_lower - path).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((r.terminal_lower - terminal).cwiseAbs().maxCoeff(), 1e-12);
  }
}

TEST(ContactUncertaintyTightening, PositionBoundCanRejectGapWithoutClipping)
{
  auto i = fixture(); ASSERT_TRUE(ContactUncertaintyTightening::evaluate(i).feasible);
  i.deck_error.position_m = 0.006;
  const auto r = ContactUncertaintyTightening::evaluate(i);
  ASSERT_TRUE(r.valid); EXPECT_FALSE(r.feasible);
  EXPECT_NEAR(r.terminal_lower(0), -0.001 / 0.2, 1e-14);
  EXPECT_NEAR(r.terminal_lower(20), -0.001 / 0.01, 1e-14);
}

TEST(ContactUncertaintyTightening, RotationAndMaterialVelocityIncludeLeverArms)
{
  auto i = fixture(); i.deck.angular_velocity_deck_radps = {0.1, -0.2, 0.3};
  i.deck_error.position_m = 0.001; i.uav.orientation_rad = 0.01;
  const auto r = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(r.valid);
  EXPECT_GT(r.position_error_bounds_m.head<4>().minCoeff(), 0.001);
  EXPECT_GT(r.velocity_error_bounds_mps.head<4>().minCoeff(), 0.0);
  EXPECT_GT(r.velocity_error_bounds_mps(4), 0.0);
  EXPECT_NE(r.position_error_bounds_m(0), r.position_error_bounds_m(1));
}

TEST(ContactUncertaintyTightening, EffectiveMassUpperIncludesUncertainNormal)
{
  auto i = fixture(); i.parameters.r_bc_body_m.x() = 0.08;
  i.parameters.inertia_com_body_kgm2(0, 1) = 0.003;
  i.parameters.inertia_com_body_kgm2(1, 0) = 0.003;
  TerminalImpactOutput nominal;
  ASSERT_TRUE(TerminalNominalModel::impact_output(i.state, i.control, i.deck, i.parameters, &nominal));
  i.deck_error.orientation_rad = 0.02;
  const auto r = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(r.valid);
  EXPECT_GT(r.effective_mass_upper_kg, nominal.effective_mass_kg);
  EXPECT_LE(r.effective_mass_upper_kg, i.parameters.mass_kg + 1e-14);
}

TEST(ContactUncertaintyTightening, EveryRadiusOnlyTightensAllMargins)
{
  const auto zero = fixture();
  for (int channel = 0; channel < 12; ++channel) {
    auto i = zero; auto last = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(last.valid);
    for (int k = 1; k < 30; ++k) {
      const double e = 0.0001 * k;
      double * radii[]{&i.uav.position_m, &i.uav.velocity_mps, &i.uav.orientation_rad,
        &i.uav.angular_velocity_radps, &i.deck_error.position_m, &i.deck_error.velocity_mps,
        &i.deck_error.orientation_rad, &i.deck_error.angular_velocity_radps,
        &i.thrust_error_n, &i.previous_thrust_error_n, &i.previous_rate_error_radps, &i.time_error_s};
      *radii[channel] = e;
      const auto r = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(r.valid);
      EXPECT_LE((r.path_lower - last.path_lower).maxCoeff(), 1e-14);
      EXPECT_LE((r.terminal_lower - last.terminal_lower).maxCoeff(), 1e-14);
      EXPECT_FALSE(r.feasible && !last.feasible); last = r;
    }
  }
}

TEST(ContactUncertaintyTightening, TimeRadiusUsesBothBodyMotionEnvelopes)
{
  auto i = fixture(); i.time_error_s = 0.001;
  const auto r = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(r.valid);
  EXPECT_GE(r.position_error_bounds_m.minCoeff(), 0.01);
  EXPECT_GE(r.velocity_error_bounds_mps.minCoeff(), 0.022);
  auto j = i; j.time_error_s = 0.002;
  const auto more = ContactUncertaintyTightening::evaluate(j); ASSERT_TRUE(more.valid);
  EXPECT_LE((more.terminal_lower - r.terminal_lower).maxCoeff(), 0.0);
}

TEST(ContactUncertaintyTightening, CurrentAndPreviousControlsTightenSlew)
{
  auto i = fixture(); i.control.collective_thrust_n += 2.9;
  const auto zero = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(zero.feasible);
  auto boundary = i; boundary.control.collective_thrust_n = boundary.previous_control.collective_thrust_n + 3.0;
  const auto unresolved = ContactUncertaintyTightening::evaluate(boundary);
  EXPECT_TRUE(unresolved.valid); EXPECT_FALSE(unresolved.feasible); EXPECT_FALSE(unresolved.numerically_resolved);
  i.thrust_error_n = 0.06; i.previous_thrust_error_n = 0.06;
  const auto r = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(r.valid);
  EXPECT_FALSE(r.feasible); EXPECT_LT(r.path_lower(28), 0.0);
  i = fixture(); i.control.body_rate_sp_frd_radps.x() = 0.14;
  i.uav.angular_velocity_radps = 0.006; i.previous_rate_error_radps = 0.006;
  EXPECT_LT(ContactUncertaintyTightening::evaluate(i).path_lower(30), 0.0);
}

TEST(ContactUncertaintyTightening, UnitQuaternionSignDoesNotChangeSet)
{
  auto i = fixture(); i.deck_error.orientation_rad = 0.01;
  const auto a = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(a.valid);
  i.state.orientation_body_frd_to_ned.coeffs() *= -1.0;
  i.deck.orientation_deck_up_to_ned.coeffs() *= -1.0;
  const auto b = ContactUncertaintyTightening::evaluate(i); ASSERT_TRUE(b.valid);
  EXPECT_EQ((a.terminal_lower - b.terminal_lower).norm(), 0.0);
}

TEST(ContactUncertaintyTightening, InvalidAndUnboundedInputsFailClosed)
{
  auto base = fixture();
  const double bad[]{-0.01, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()};
  for (int channel = 0; channel < 20; ++channel) {
    for (double e : bad) {
      auto i = base;
      double * entries[]{&i.uav.position_m, &i.uav.velocity_mps, &i.uav.orientation_rad,
        &i.uav.angular_velocity_radps, &i.deck_error.position_m, &i.deck_error.velocity_mps,
        &i.deck_error.orientation_rad, &i.deck_error.angular_velocity_radps,
        &i.thrust_error_n, &i.previous_thrust_error_n, &i.previous_rate_error_radps, &i.time_error_s,
        &i.uav_motion.speed_mps, &i.uav_motion.acceleration_mps2, &i.uav_motion.angular_speed_radps,
        &i.uav_motion.angular_acceleration_radps2, &i.deck_motion.speed_mps,
        &i.deck_motion.acceleration_mps2, &i.deck_motion.angular_speed_radps,
        &i.deck_motion.angular_acceleration_radps2};
      *entries[channel] = e; rejected(i);
    }
  }
  base.uav.orientation_rad = 3.15; rejected(base);
}

TEST(ContactUncertaintyTightening, InvalidNominalPhysicsStateAndGeometryFailClosed)
{
  auto i = fixture(); i.state.orientation_body_frd_to_ned.w() = 2.0; rejected(i);
  i = fixture(); i.state.orientation_body_frd_to_ned.w() = 1.0 + 1e-9; rejected(i);
  i = fixture(); i.deck.orientation_deck_up_to_ned.x() = 1.0 + 1e-9; rejected(i);
  i = fixture(); i.parameters.evidence = "CALIBRATED"; rejected(i);
  i = fixture(); i.parameters.inertia_com_body_kgm2(0, 0) = -1.0; rejected(i);
  i = fixture(); i.parameters.support_points_body_m[0] = i.parameters.support_points_body_m[1]; rejected(i);
}

TEST(ContactUncertaintyTightening, InconsistentMotionEnvelopeFailsClosed)
{
  auto i = fixture(); i.state.velocity_com_ned_mps.x() = 0.1;
  i.uav_motion.speed_mps = 0.1; i.uav.velocity_mps = 0.001; rejected(i);
  i = fixture(); i.deck_motion.angular_speed_radps = 0.0;
  i.deck_error.angular_velocity_radps = 0.001; rejected(i);
}

TEST(ContactUncertaintyTightening, FiniteOverflowFailsWithoutPayload)
{
  auto i = fixture(); i.uav.position_m = 1e308; i.deck_error.position_m = 1e308; rejected(i);
  i = fixture(); i.uav_motion.acceleration_mps2 = 1e308; i.time_error_s = 1e308; rejected(i);
  i = fixture(); i.uav.angular_velocity_radps = 1e200;
  i.uav_motion.angular_speed_radps = 1e200; rejected(i);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
