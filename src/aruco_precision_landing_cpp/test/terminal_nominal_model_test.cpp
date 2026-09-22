// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/terminal_nominal_model.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <gtest/gtest.h>
#include <Eigen/Geometry>

namespace aruco_precision_landing_cpp
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kTol = 1.0e-9;

TerminalDeckNode level_deck()
{
  TerminalDeckNode deck;
  deck.orientation_deck_up_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX()));
  return deck;
}

TerminalNominalState contact_state(const TerminalNominalParameters & p, double gap_m = 0.0)
{
  TerminalNominalState state;
  const Eigen::Vector3d r_gc = p.r_bc_body_m - p.r_bg_body_m;
  state.position_com_ned_m = -r_gc + Eigen::Vector3d{0.0, 0.0, -gap_m};
  return state;
}

TerminalNominalControl hover_control(const TerminalNominalParameters & p)
{
  TerminalNominalControl control;
  control.collective_thrust_n = p.mass_kg * p.gravity_mps2;
  return control;
}

void expect_vec(
  const Eigen::Vector3d & actual, const Eigen::Vector3d & expected,
  double tolerance = kTol)
{
  ASSERT_TRUE(actual.allFinite());
  EXPECT_LE((actual - expected).cwiseAbs().maxCoeff(), tolerance);
}

double quaternion_physical_distance(
  const Eigen::Quaterniond & a, const Eigen::Quaterniond & b)
{
  const double dot = std::abs(a.normalized().coeffs().dot(b.normalized().coeffs()));
  return 2.0 * std::acos(std::clamp(dot, 0.0, 1.0));
}

TerminalNominalState integrate(
  TerminalNominalState state, const TerminalNominalControl & control,
  const TerminalNominalParameters & parameters, double dt, int steps)
{
  for (int i = 0; i < steps; ++i) {
    TerminalNominalState next;
    std::string reason;
    EXPECT_TRUE(TerminalNominalModel::rk4_step(
      state, control, parameters, dt, &next, &reason)) << reason;
    state = next;
  }
  return state;
}

TEST(TerminalNominalModelTest, SyntheticParametersMatchFrozenEvidence)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  std::string reason;
  EXPECT_TRUE(TerminalNominalModel::validate_parameters(p, &reason)) << reason;
  EXPECT_EQ(p.evidence, "SYNTHETIC_DEVELOPMENT");
  EXPECT_DOUBLE_EQ(p.mass_kg, 1.5);
  EXPECT_DOUBLE_EQ(p.restitution, 0.15);
  expect_vec(p.r_bg_body_m, {0.02, -0.01, 0.03});
  EXPECT_DOUBLE_EQ(TerminalNominalModel::kNominalDtS, 0.05);
  EXPECT_EQ(TerminalNominalModel::kNominalHorizonSteps, 20);
}

TEST(TerminalNominalModelTest, HoverEquilibrium)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState state;
  state.position_com_ned_m = {1.0, -2.0, 3.0};
  const auto u = hover_control(p);
  TerminalNominalDerivative derivative;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::continuous_dynamics(
    state, u, p, &derivative, &reason)) << reason;
  expect_vec(derivative.position_dot_ned_mps, Eigen::Vector3d::Zero());
  expect_vec(derivative.velocity_dot_ned_mps2, Eigen::Vector3d::Zero(), 1e-12);
  EXPECT_NEAR(derivative.quaternion_dot.norm(), 0.0, 1e-12);

  TerminalNominalState next;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    state, u, p, 0.05, &next, &reason)) << reason;
  expect_vec(next.position_com_ned_m, state.position_com_ned_m, 1e-12);
  expect_vec(next.velocity_com_ned_mps, Eigen::Vector3d::Zero(), 1e-12);
  EXPECT_NEAR(next.orientation_body_frd_to_ned.norm(), 1.0, 1e-12);
}

TEST(TerminalNominalModelTest, FreeFallAndPureTranslation)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState state;
  state.velocity_com_ned_mps = {0.4, -0.2, 0.1};
  TerminalNominalControl control;
  TerminalNominalState next;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    state, control, p, 0.05, &next, &reason)) << reason;
  const Eigen::Vector3d expected_position =
    state.position_com_ned_m + state.velocity_com_ned_mps * 0.05 +
    Eigen::Vector3d{0.0, 0.0, 0.5 * p.gravity_mps2 * 0.05 * 0.05};
  const Eigen::Vector3d expected_velocity =
    state.velocity_com_ned_mps + Eigen::Vector3d{0.0, 0.0, p.gravity_mps2 * 0.05};
  expect_vec(next.position_com_ned_m, expected_position, 1e-12);
  expect_vec(next.velocity_com_ned_mps, expected_velocity, 1e-12);
}

TEST(TerminalNominalModelTest, BodyRateUsesHamiltonRightMultiplication)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState state;
  state.orientation_body_frd_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitY()));
  TerminalNominalControl control;
  control.body_rate_sp_frd_radps = {0.3, -0.2, 0.4};
  TerminalNominalDerivative derivative;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::continuous_dynamics(
    state, control, p, &derivative, &reason)) << reason;
  Eigen::Quaterniond omega_q{0.0, 0.3, -0.2, 0.4};
  Eigen::Quaterniond expected = state.orientation_body_frd_to_ned * omega_q;
  expected.coeffs() *= 0.5;
  EXPECT_NEAR(derivative.quaternion_dot.w(), expected.w(), 1e-12);
  EXPECT_NEAR(derivative.quaternion_dot.x(), expected.x(), 1e-12);
  EXPECT_NEAR(derivative.quaternion_dot.y(), expected.y(), 1e-12);
  EXPECT_NEAR(derivative.quaternion_dot.z(), expected.z(), 1e-12);
}

TEST(TerminalNominalModelTest, Rk4PreservesQuaternionNormAndConverges)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState initial;
  initial.velocity_com_ned_mps = {0.2, -0.1, 0.05};
  initial.orientation_body_frd_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(0.25, Eigen::Vector3d{1, 2, -1}.normalized()));
  TerminalNominalControl control = hover_control(p);
  control.body_rate_sp_frd_radps = {0.5, -0.4, 0.3};

  const auto x_h = integrate(initial, control, p, 0.05, 4);
  const auto x_h2 = integrate(initial, control, p, 0.025, 8);
  const auto x_h4 = integrate(initial, control, p, 0.0125, 16);
  const auto reference = integrate(initial, control, p, 0.00625, 32);

  auto error = [&](const TerminalNominalState & x) {
      return (x.position_com_ned_m - reference.position_com_ned_m).norm() +
             (x.velocity_com_ned_mps - reference.velocity_com_ned_mps).norm() +
             quaternion_physical_distance(
        x.orientation_body_frd_to_ned, reference.orientation_body_frd_to_ned);
    };
  const double e_h = error(x_h);
  const double e_h2 = error(x_h2);
  const double e_h4 = error(x_h4);
  EXPECT_GT(e_h, e_h2);
  EXPECT_GT(e_h2, e_h4);
  EXPECT_GT(e_h / e_h2, 8.0);
  EXPECT_GT(e_h2 / e_h4, 8.0);
  for (const auto * x : {&x_h, &x_h2, &x_h4}) {
    EXPECT_NEAR(x->orientation_body_frd_to_ned.norm(), 1.0, 1e-12);
  }
}

TEST(TerminalNominalModelTest, QuaternionSignIsPhysicallyEquivalent)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState a = contact_state(p, 0.4);
  a.orientation_body_frd_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d{1, -2, 3}.normalized()));
  TerminalNominalState b = a;
  b.orientation_body_frd_to_ned.coeffs() *= -1.0;
  TerminalNominalControl u = hover_control(p);
  u.body_rate_sp_frd_radps = {0.2, -0.1, 0.15};
  TerminalNominalState na, nb;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(a, u, p, 0.05, &na, &reason)) << reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(b, u, p, 0.05, &nb, &reason)) << reason;
  expect_vec(na.position_com_ned_m, nb.position_com_ned_m, 1e-12);
  expect_vec(na.velocity_com_ned_mps, nb.velocity_com_ned_mps, 1e-12);
  EXPECT_LT(std::abs(na.orientation_body_frd_to_ned.coeffs().dot(
    nb.orientation_body_frd_to_ned.coeffs()) + 1.0), 1e-12);

  const auto ca = TerminalNominalModel::contact_output(a, u, level_deck(), p);
  const auto cb = TerminalNominalModel::contact_output(b, u, level_deck(), p);
  ASSERT_TRUE(ca.valid && cb.valid);
  EXPECT_LE((TerminalNominalModel::pack_contact_output(ca.output) -
    TerminalNominalModel::pack_contact_output(cb.output)).cwiseAbs().maxCoeff(), 1e-10);
}

TEST(TerminalNominalModelTest, NonzeroBodyComOffsetClosesContactInterface)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState state = contact_state(p, 0.35);
  state.position_com_ned_m += Eigen::Vector3d{0.3, -0.2, 0.1};
  state.orientation_body_frd_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(0.22, Eigen::Vector3d{1.0, 1.5, -0.5}.normalized()));
  TerminalNominalControl control = hover_control(p);
  control.body_rate_sp_frd_radps = {0.4, -0.3, 0.2};
  TerminalDeckNode deck = level_deck();
  deck.position_ned_m = {-0.1, 0.2, 0.05};
  deck.velocity_ned_mps = {0.05, -0.03, 0.02};
  deck.angular_velocity_deck_radps = {0.1, -0.08, 0.05};

  const auto wrapped = TerminalNominalModel::contact_output(state, control, deck, p, 5.0);
  ASSERT_TRUE(wrapped.valid) << wrapped.failure_reason;

  ContactRelativeStateInput input;
  input.geometry.uav_contact_reference_body_frd_m = p.r_bc_body_m;
  input.geometry.support_points_body_frd_m = p.support_points_body_m;
  input.geometry.deck_target_contact_reference_deck_m = p.r_dc_deck_m;
  input.geometry.deck_half_length_x_m = p.deck_half_length_x_m;
  input.geometry.deck_half_width_y_m = p.deck_half_width_y_m;
  const Eigen::Matrix3d rb = state.orientation_body_frd_to_ned.toRotationMatrix();
  const Eigen::Matrix3d rd = deck.orientation_deck_up_to_ned.toRotationMatrix();
  input.uav.position_ned_m = state.position_com_ned_m - rb * p.r_bg_body_m;
  input.uav.linear_velocity_origin_ned_mps =
    state.velocity_com_ned_mps - rb * control.body_rate_sp_frd_radps.cross(p.r_bg_body_m);
  input.uav.orientation_body_frd_to_ned = state.orientation_body_frd_to_ned;
  input.uav.angular_velocity_body_frd_radps = control.body_rate_sp_frd_radps;
  input.deck.position_ned_m = deck.position_ned_m;
  input.deck.linear_velocity_origin_ned_mps = deck.velocity_ned_mps;
  input.deck.orientation_deck_up_to_ned = deck.orientation_deck_up_to_ned;
  input.deck.angular_velocity_ned_radps = rd * deck.angular_velocity_deck_radps;
  input.uav.pose_valid = input.uav.twist_valid = true;
  input.deck.pose_valid = input.deck.twist_valid = true;
  input.uav.pose_sample_time_s = input.uav.twist_sample_time_s = 5.0;
  input.deck.pose_sample_time_s = input.deck.twist_sample_time_s = 5.0;
  input.timing.evaluation_time_s = 5.0;
  const auto direct = ContactRelativeState::compute(input);
  ASSERT_TRUE(direct.valid) << direct.failure_reason;
  EXPECT_LE((TerminalNominalModel::pack_contact_output(wrapped.output) -
    TerminalNominalModel::pack_contact_output(direct.output)).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(TerminalNominalModelTest, ContactSupportKinematicsPreserveSignedViolation)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  auto state = contact_state(p, -0.05);
  TerminalNominalControl control = hover_control(p);
  control.body_rate_sp_frd_radps = {0.2, -0.3, 0.1};
  auto deck = level_deck();
  deck.angular_velocity_deck_radps = {0.1, 0.2, -0.15};
  const auto contact = TerminalNominalModel::contact_output(state, control, deck, p);
  ASSERT_TRUE(contact.valid);
  bool has_negative = false;
  for (const auto & support : contact.output.support_points) {
    has_negative |= support.signed_gap_m < 0.0;
    EXPECT_TRUE(std::isfinite(support.normal_relative_velocity_mps));
    EXPECT_TRUE(support.tangential_relative_velocity_deck_mps.allFinite());
  }
  EXPECT_TRUE(has_negative);
}

TEST(TerminalNominalModelTest, ImpactSeparatingDoesNotCreateRawAttractiveImpulse)
{
  auto p = TerminalNominalModel::synthetic_development_parameters();
  auto state = contact_state(p);
  state.velocity_com_ned_mps = {0.0, 0.0, -0.2};
  const auto control = hover_control(p);
  TerminalImpactOutput impact;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::impact_output(
    state, control, level_deck(), p, &impact, &reason)) << reason;
  EXPECT_GT(impact.signed_normal_velocity_mps, 0.0);
  EXPECT_DOUBLE_EQ(impact.raw_approach_speed_mps, 0.0);
  EXPECT_DOUBLE_EQ(impact.raw_normal_impulse_ns, 0.0);
  EXPECT_GT(impact.raw_separating_speed_mps, 0.0);
  EXPECT_LE(impact.smooth_approach_speed_mps, p.smooth_positive_epsilon_mps / 2.0);
}

TEST(TerminalNominalModelTest, ImpactApproachRestitutionAndSmoothingBounds)
{
  auto p = TerminalNominalModel::synthetic_development_parameters();
  auto state = contact_state(p);
  state.velocity_com_ned_mps = {0.03, -0.04, 0.2};
  TerminalNominalControl control = hover_control(p);
  control.body_rate_sp_frd_radps = {0.4, -0.2, 0.3};

  for (double restitution : {0.0, 1.0}) {
    p.restitution = restitution;
    TerminalImpactOutput impact;
    std::string reason;
    ASSERT_TRUE(TerminalNominalModel::impact_output(
      state, control, level_deck(), p, &impact, &reason)) << reason;
    EXPECT_LT(impact.signed_normal_velocity_mps, 0.0);
    EXPECT_GT(impact.raw_approach_speed_mps, 0.0);
    EXPECT_GT(impact.raw_normal_impulse_ns, 0.0);
    EXPECT_NEAR(
      impact.raw_separating_speed_mps,
      restitution * impact.raw_approach_speed_mps, 1e-12);
    EXPECT_GE(impact.smooth_approach_speed_mps, impact.raw_approach_speed_mps);
    EXPECT_LE(
      impact.smooth_approach_speed_mps - impact.raw_approach_speed_mps,
      p.smooth_positive_epsilon_mps / 2.0 + 1e-15);
  }
}

TEST(TerminalNominalModelTest, ImpactEffectiveMassDependsOnLeverArmAndInertia)
{
  auto p = TerminalNominalModel::synthetic_development_parameters();
  auto state = contact_state(p);
  state.orientation_body_frd_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitY()));
  state.velocity_com_ned_mps.z() = 0.1;
  TerminalImpactOutput baseline, changed;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::impact_output(
    state, hover_control(p), level_deck(), p, &baseline, &reason)) << reason;
  p.inertia_com_body_kgm2 *= 4.0;
  ASSERT_TRUE(TerminalNominalModel::impact_output(
    state, hover_control(p), level_deck(), p, &changed, &reason)) << reason;
  EXPECT_NE(baseline.effective_mass_kg, changed.effective_mass_kg);
  EXPECT_GT(changed.effective_mass_kg, baseline.effective_mass_kg);
}

TEST(TerminalNominalModelTest, ResidualAndConstraintLayoutsAreFinite)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  auto state = contact_state(p, 0.02);
  state.velocity_com_ned_mps.z() = 0.03;
  const auto u = hover_control(p);
  auto previous = u;
  previous.body_rate_sp_frd_radps.x() = 0.01;
  Eigen::Matrix<double, 20, 1> stage;
  Eigen::Matrix<double, 15, 1> terminal;
  Eigen::Matrix<double, 39, 1> path;
  Eigen::Matrix<double, 42, 1> terminal_constraints;
  std::string reason;
  EXPECT_TRUE(TerminalNominalModel::stage_residual(
    state, previous, u, level_deck(), p, &stage, &reason)) << reason;
  EXPECT_TRUE(TerminalNominalModel::terminal_residual(
    state, u, level_deck(), p, &terminal, &reason)) << reason;
  EXPECT_TRUE(TerminalNominalModel::path_margins(
    state, previous, u, level_deck(), p, &path, &reason)) << reason;
  EXPECT_TRUE(TerminalNominalModel::terminal_margins(
    state, u, level_deck(), p, &terminal_constraints, &reason)) << reason;
  EXPECT_TRUE(stage.allFinite());
  EXPECT_TRUE(terminal.allFinite());
  EXPECT_TRUE(path.allFinite());
  EXPECT_TRUE(terminal_constraints.allFinite());
}

TEST(TerminalNominalModelTest, RejectsInvalidPhysicalParameters)
{
  const auto good = TerminalNominalModel::synthetic_development_parameters();
  std::string reason;
  for (double mass : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
    auto p = good; p.mass_kg = mass;
    EXPECT_FALSE(TerminalNominalModel::validate_parameters(p, &reason));
  }
  auto p = good;
  p.inertia_com_body_kgm2(2, 2) = -0.01;
  EXPECT_FALSE(TerminalNominalModel::validate_parameters(p, &reason));
  p = good;
  p.inertia_com_body_kgm2(0, 1) = 0.01;
  EXPECT_FALSE(TerminalNominalModel::validate_parameters(p, &reason));
  for (double e : {-0.01, 1.01, std::numeric_limits<double>::quiet_NaN()}) {
    p = good; p.restitution = e;
    EXPECT_FALSE(TerminalNominalModel::validate_parameters(p, &reason));
  }
  p = good; p.mass_kg = 1e-308;
  EXPECT_FALSE(TerminalNominalModel::validate_parameters(p, &reason));
}

TEST(TerminalNominalModelTest, RejectsNonfiniteStateControlDeckAndBadQuaternion)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  std::string reason;
  auto state = contact_state(p);
  state.position_com_ned_m.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(TerminalNominalModel::validate_state(state, &reason));
  state = contact_state(p);
  state.orientation_body_frd_to_ned = Eigen::Quaterniond{2.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(TerminalNominalModel::validate_state(state, &reason));
  auto control = hover_control(p);
  control.collective_thrust_n = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(TerminalNominalModel::validate_control(control, &reason));
  auto deck = level_deck();
  deck.velocity_ned_mps.y() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(TerminalNominalModel::validate_deck_node(deck, &reason));
}

TEST(TerminalNominalModelTest, DeterministicReplayIsBitwiseStable)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  TerminalNominalState state = contact_state(p, 0.3);
  state.velocity_com_ned_mps = {0.4, -0.2, 0.1};
  state.orientation_body_frd_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(0.15, Eigen::Vector3d{1, 2, 3}.normalized()));
  auto control = hover_control(p);
  control.body_rate_sp_frd_radps = {0.1, -0.2, 0.3};
  TerminalNominalState first, second;
  std::string reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    state, control, p, 0.05, &first, &reason)) << reason;
  ASSERT_TRUE(TerminalNominalModel::rk4_step(
    state, control, p, 0.05, &second, &reason)) << reason;
  EXPECT_EQ(TerminalNominalModel::pack_state(first), TerminalNominalModel::pack_state(second));
  const auto c1 = TerminalNominalModel::contact_output(state, control, level_deck(), p);
  const auto c2 = TerminalNominalModel::contact_output(state, control, level_deck(), p);
  ASSERT_TRUE(c1.valid && c2.valid);
  EXPECT_EQ(
    TerminalNominalModel::pack_contact_output(c1.output),
    TerminalNominalModel::pack_contact_output(c2.output));
}

TEST(TerminalNominalModelTest, ParameterAndLayoutPackingAreFrozen)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  const auto packed = TerminalNominalModel::pack_parameters(p);
  EXPECT_DOUBLE_EQ(packed(0), 1.5);
  EXPECT_DOUBLE_EQ(packed(1), 9.81);
  EXPECT_DOUBLE_EQ(packed(2), 0.025);
  EXPECT_DOUBLE_EQ(packed(3), 0.030);
  EXPECT_DOUBLE_EQ(packed(4), 0.045);
  EXPECT_DOUBLE_EQ(packed(8), 0.02);
  EXPECT_DOUBLE_EQ(packed(11), 0.0);
  EXPECT_DOUBLE_EQ(packed(13), 0.227);
  EXPECT_DOUBLE_EQ(packed(29), 1.2);
  EXPECT_DOUBLE_EQ(packed(31), 0.15);
  EXPECT_DOUBLE_EQ(packed(32), 1e-4);
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
