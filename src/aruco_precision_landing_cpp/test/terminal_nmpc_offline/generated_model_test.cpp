// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/terminal_nominal_model.hpp"
#include "terminal_nmpc_model.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <Eigen/Geometry>

namespace aruco_precision_landing_cpp
{
namespace
{
constexpr int kInputDim = 70;
constexpr int kOutputDim = 186;
constexpr int kJacobianSize = kInputDim * kOutputDim;
constexpr double kPi = 3.14159265358979323846;

using CasadiFunction = int (*)(
  const casadi_real **, casadi_real **, casadi_int *, casadi_real *, int);
using CasadiWork = int (*)(casadi_int *, casadi_int *, casadi_int *, casadi_int *);

std::vector<double> call_casadi(
  CasadiFunction function, CasadiWork work_function, const std::vector<double> & input,
  int output_size)
{
  casadi_int sz_arg = 0;
  casadi_int sz_res = 0;
  casadi_int sz_iw = 0;
  casadi_int sz_w = 0;
  EXPECT_EQ(work_function(&sz_arg, &sz_res, &sz_iw, &sz_w), 0);
  EXPECT_GE(sz_arg, 1);
  EXPECT_GE(sz_res, 1);
  std::vector<casadi_int> iw(static_cast<std::size_t>(sz_iw));
  std::vector<casadi_real> work(static_cast<std::size_t>(sz_w));
  std::vector<double> output(static_cast<std::size_t>(output_size));
  const casadi_real * arguments[] = {input.data()};
  casadi_real * results[] = {output.data()};
  EXPECT_EQ(function(arguments, results, iw.data(), work.data(), 0), 0);
  return output;
}

TerminalDeckNode level_deck()
{
  TerminalDeckNode deck;
  deck.orientation_deck_up_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX()));
  return deck;
}

TerminalNominalState nominal_contact_state(const TerminalNominalParameters & p, double gap_m)
{
  TerminalNominalState state;
  state.position_com_ned_m =
    -(p.r_bc_body_m - p.r_bg_body_m) + Eigen::Vector3d{0.0, 0.0, -gap_m};
  return state;
}

TerminalNominalControl hover_control(const TerminalNominalParameters & p)
{
  TerminalNominalControl control;
  control.collective_thrust_n = p.mass_kg * p.gravity_mps2;
  return control;
}

std::vector<double> make_input(
  const TerminalNominalState & state, const TerminalNominalControl & previous,
  const TerminalNominalControl & control, const TerminalDeckNode & deck,
  const TerminalNominalParameters & parameters)
{
  std::vector<double> w(kInputDim, 0.0);
  const auto x = TerminalNominalModel::pack_state(state);
  const auto a = TerminalNominalModel::pack_control(previous);
  const auto u = TerminalNominalModel::pack_control(control);
  const auto d = TerminalNominalModel::pack_deck_node(deck);
  const auto p = TerminalNominalModel::pack_parameters(parameters);
  std::copy(x.data(), x.data() + x.size(), w.begin());
  std::copy(a.data(), a.data() + a.size(), w.begin() + 10);
  std::copy(u.data(), u.data() + u.size(), w.begin() + 14);
  std::copy(d.data(), d.data() + d.size(), w.begin() + 18);
  std::copy(p.data(), p.data() + p.size(), w.begin() + 37);
  return w;
}

std::vector<double> reference_output(
  const TerminalNominalState & state, const TerminalNominalControl & previous,
  const TerminalNominalControl & control, const TerminalDeckNode & deck,
  const TerminalNominalParameters & parameters)
{
  std::vector<double> output(kOutputDim, 0.0);
  TerminalNominalDerivative derivative;
  std::string reason;
  EXPECT_TRUE(TerminalNominalModel::continuous_dynamics(
    state, control, parameters, &derivative, &reason)) << reason;
  Eigen::Matrix<double, 10, 1> continuous;
  continuous.segment<3>(0) = derivative.position_dot_ned_mps;
  continuous.segment<3>(3) = derivative.velocity_dot_ned_mps2;
  continuous(6) = derivative.quaternion_dot.w();
  continuous(7) = derivative.quaternion_dot.x();
  continuous(8) = derivative.quaternion_dot.y();
  continuous(9) = derivative.quaternion_dot.z();

  TerminalNominalState next;
  EXPECT_TRUE(TerminalNominalModel::rk4_step(
    state, control, parameters, 0.05, &next, &reason)) << reason;
  Eigen::Matrix<double, 14, 1> discrete;
  discrete.segment<10>(0) = TerminalNominalModel::pack_state(next);
  discrete.segment<4>(10) = TerminalNominalModel::pack_control(control);

  const auto contact =
    TerminalNominalModel::contact_output(state, control, deck, parameters);
  EXPECT_TRUE(contact.valid) << contact.failure_reason;
  const auto contact_flat = TerminalNominalModel::pack_contact_output(contact.output);

  TerminalImpactOutput impact;
  EXPECT_TRUE(TerminalNominalModel::impact_output(
    state, control, deck, parameters, &impact, &reason)) << reason;
  const auto impact_flat = TerminalNominalModel::pack_impact_output(impact);

  Eigen::Matrix<double, 20, 1> stage;
  Eigen::Matrix<double, 15, 1> terminal;
  Eigen::Matrix<double, 39, 1> path;
  Eigen::Matrix<double, 42, 1> terminal_margins;
  EXPECT_TRUE(TerminalNominalModel::stage_residual(
    state, previous, control, deck, parameters, &stage, &reason)) << reason;
  EXPECT_TRUE(TerminalNominalModel::terminal_residual(
    state, previous, deck, parameters, &terminal, &reason)) << reason;
  EXPECT_TRUE(TerminalNominalModel::path_margins(
    state, previous, control, deck, parameters, &path, &reason)) << reason;
  EXPECT_TRUE(TerminalNominalModel::terminal_margins(
    state, previous, deck, parameters, &terminal_margins, &reason)) << reason;

  int index = 0;
  auto append = [&](const auto & vector) {
      std::copy(vector.data(), vector.data() + vector.size(), output.begin() + index);
      index += static_cast<int>(vector.size());
    };
  append(continuous);
  append(discrete);
  append(contact_flat);
  append(impact_flat);
  append(stage);
  append(terminal);
  append(path);
  append(terminal_margins);
  EXPECT_EQ(index, kOutputDim);
  return output;
}

void expect_same(
  const std::vector<double> & actual, const std::vector<double> & expected,
  double absolute_tolerance = 1e-9)
{
  ASSERT_EQ(actual.size(), expected.size());
  double max_error = 0.0;
  std::size_t max_index = 0;
  for (std::size_t i = 0; i < actual.size(); ++i) {
    ASSERT_TRUE(std::isfinite(actual[i])) << "index=" << i;
    ASSERT_TRUE(std::isfinite(expected[i])) << "index=" << i;
    const double error = std::abs(actual[i] - expected[i]);
    if (error > max_error) {
      max_error = error;
      max_index = i;
    }
  }
  EXPECT_LE(max_error, absolute_tolerance)
    << "maximum error at aggregate output index " << max_index
    << " actual=" << actual[max_index] << " expected=" << expected[max_index];
}

struct Sample
{
  TerminalNominalState state;
  TerminalNominalControl previous;
  TerminalNominalControl control;
  TerminalDeckNode deck;
};

std::vector<Sample> frozen_samples(const TerminalNominalParameters & p)
{
  const auto hover = hover_control(p);
  std::vector<Sample> samples;

  Sample hover_sample{nominal_contact_state(p, 0.25), hover, hover, level_deck()};
  samples.push_back(hover_sample);

  Sample translation = hover_sample;
  translation.state.position_com_ned_m += Eigen::Vector3d{0.3, -0.2, -0.1};
  translation.state.velocity_com_ned_mps = {0.4, -0.3, 0.12};
  samples.push_back(translation);

  Sample attitude = hover_sample;
  attitude.state.orientation_body_frd_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(
      0.45, Eigen::Vector3d{1.0, -2.0, 0.5}.normalized()));
  samples.push_back(attitude);

  Sample rate = attitude;
  rate.previous.body_rate_sp_frd_radps = {-0.1, 0.05, -0.08};
  rate.control.body_rate_sp_frd_radps = {0.35, -0.25, 0.18};
  rate.control.collective_thrust_n += 1.2;
  samples.push_back(rate);

  Sample moving = rate;
  moving.deck.position_ned_m = {-0.2, 0.1, 0.05};
  moving.deck.velocity_ned_mps = {0.25, -0.15, 0.08};
  moving.deck.orientation_deck_up_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(
      0.12, Eigen::Vector3d::UnitZ())) *
    Eigen::Quaterniond(Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX()));
  moving.deck.angular_velocity_deck_radps = {0.15, -0.12, 0.10};
  moving.deck.desired_contact_position_deck_m = {0.03, -0.02, 0.0};
  moving.deck.desired_contact_velocity_deck_mps = {0.02, 0.01, -0.01};
  samples.push_back(moving);

  Sample near_boundary = hover_sample;
  near_boundary.state.position_com_ned_m.x() += 1.02;
  near_boundary.state.position_com_ned_m.y() -= 1.01;
  near_boundary.state.position_com_ned_m.z() += 0.24;
  near_boundary.state.velocity_com_ned_mps = {0.10, -0.08, 0.04};
  near_boundary.control.body_rate_sp_frd_radps = {0.08, -0.06, 0.04};
  samples.push_back(near_boundary);

  return samples;
}

TEST(GeneratedTerminalModelTest, GeneratedCMatchesCppNominalModelAcrossFrozenSamples)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  for (const auto & sample : frozen_samples(p)) {
    const auto input =
      make_input(sample.state, sample.previous, sample.control, sample.deck, p);
    const auto generated =
      call_casadi(terminal_all, terminal_all_work, input, kOutputDim);
    const auto reference =
      reference_output(sample.state, sample.previous, sample.control, sample.deck, p);
    expect_same(generated, reference, 1e-9);
  }
}

TEST(GeneratedTerminalModelTest, QuaternionSignPhysicsAndZeroAttitudeBranchAreFinite)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  auto state = nominal_contact_state(p, 0.1);
  auto previous = hover_control(p);
  auto control = previous;
  auto deck = level_deck();

  const auto positive = call_casadi(
    terminal_all, terminal_all_work,
    make_input(state, previous, control, deck, p), kOutputDim);
  state.orientation_body_frd_to_ned.coeffs() *= -1.0;
  const auto negative = call_casadi(
    terminal_all, terminal_all_work,
    make_input(state, previous, control, deck, p), kOutputDim);

  for (double value : positive) {
    EXPECT_TRUE(std::isfinite(value));
  }
  for (double value : negative) {
    EXPECT_TRUE(std::isfinite(value));
  }
  // Continuous/discrete quaternion coordinates flip sign, but all physical contact/impact/residual/constraint blocks agree.
  for (int row = 24; row < kOutputDim; ++row) {
    EXPECT_NEAR(positive[row], negative[row], 1e-10) << "row=" << row;
  }
  EXPECT_NEAR(positive[30], 0.0, 1e-12);
  EXPECT_NEAR(positive[31], 0.0, 1e-12);
  EXPECT_NEAR(positive[32], 0.0, 1e-12);
}

TEST(GeneratedTerminalModelTest, NormalVelocitySignAndImpactStayFinite)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  auto state = nominal_contact_state(p, 0.0);
  auto control = hover_control(p);
  const auto deck = level_deck();

  state.velocity_com_ned_mps.z() = 0.15;
  auto approaching = call_casadi(
    terminal_all, terminal_all_work,
    make_input(state, control, control, deck, p), kOutputDim);
  EXPECT_LT(approaching[63], 0.0);
  EXPECT_GT(approaching[66], 0.0);
  EXPECT_GT(approaching[67], 0.0);

  state.velocity_com_ned_mps.z() = -0.15;
  auto separating = call_casadi(
    terminal_all, terminal_all_work,
    make_input(state, control, control, deck, p), kOutputDim);
  EXPECT_GT(separating[63], 0.0);
  EXPECT_LT(separating[66], 1e-7);
  for (int row = 63; row < 70; ++row) {
    EXPECT_TRUE(std::isfinite(separating[row]));
  }
}

TEST(GeneratedTerminalModelTest, CentralDifferenceValidatesDenseSymbolicJacobian)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  auto sample = frozen_samples(p).at(4);
  sample.state.position_com_ned_m += Eigen::Vector3d{-0.07, 0.05, -0.02};
  sample.control.body_rate_sp_frd_radps = {0.21, -0.16, 0.11};
  auto input =
    make_input(sample.state, sample.previous, sample.control, sample.deck, p);
  const auto jacobian =
    call_casadi(terminal_all_jac, terminal_all_jac_work, input, kJacobianSize);
  ASSERT_EQ(jacobian.size(), static_cast<std::size_t>(kJacobianSize));

  double max_ratio = 0.0;
  int worst_row = -1;
  int worst_col = -1;
  double worst_ad = 0.0;
  double worst_fd = 0.0;
  for (int col = 0; col < kInputDim; ++col) {
    const double step = 1e-6 * std::max(1.0, std::abs(input[col]));
    auto plus_input = input;
    auto minus_input = input;
    plus_input[col] += step;
    minus_input[col] -= step;
    const auto plus =
      call_casadi(terminal_all, terminal_all_work, plus_input, kOutputDim);
    const auto minus =
      call_casadi(terminal_all, terminal_all_work, minus_input, kOutputDim);
    for (int row = 0; row < kOutputDim; ++row) {
      const double fd = (plus[row] - minus[row]) / (2.0 * step);
      const double ad = jacobian[row + kOutputDim * col];
      ASSERT_TRUE(std::isfinite(fd)) << "row=" << row << " col=" << col;
      ASSERT_TRUE(std::isfinite(ad)) << "row=" << row << " col=" << col;
      const double tolerance = 3e-6 + 2e-5 * std::abs(fd);
      const double ratio = std::abs(ad - fd) / tolerance;
      if (ratio > max_ratio) {
        max_ratio = ratio;
        worst_row = row;
        worst_col = col;
        worst_ad = ad;
        worst_fd = fd;
      }
    }
  }
  EXPECT_LE(max_ratio, 1.0)
    << "worst row=" << worst_row << " col=" << worst_col
    << " AD=" << worst_ad << " FD=" << worst_fd;
}

TEST(GeneratedTerminalModelTest, TerminalRowsDoNotDependOnDummyCurrentControl)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  const auto sample = frozen_samples(p).at(4);
  const auto input =
    make_input(sample.state, sample.previous, sample.control, sample.deck, p);
  const auto jacobian =
    call_casadi(terminal_all_jac, terminal_all_jac_work, input, kJacobianSize);

  double maximum = 0.0;
  for (int col = 14; col < 18; ++col) {
    for (int row = 90; row < 105; ++row) {
      maximum = std::max(maximum, std::abs(jacobian[row + kOutputDim * col]));
    }
    for (int row = 144; row < 186; ++row) {
      maximum = std::max(maximum, std::abs(jacobian[row + kOutputDim * col]));
    }
  }
  EXPECT_LE(maximum, 1e-14);
}

TEST(GeneratedTerminalModelTest, AttitudeOptimizationSampleRemainsInside120DegreeDomain)
{
  const auto p = TerminalNominalModel::synthetic_development_parameters();
  auto state = nominal_contact_state(p, 0.2);
  state.orientation_body_frd_to_ned =
    Eigen::Quaterniond(Eigen::AngleAxisd(
      2.0, Eigen::Vector3d{1.0, 0.5, -0.2}.normalized()));
  const auto control = hover_control(p);
  const auto output = call_casadi(
    terminal_all, terminal_all_work,
    make_input(state, control, control, level_deck(), p), kOutputDim);
  const Eigen::Vector3d phi{output[30], output[31], output[32]};
  EXPECT_LT(phi.norm(), 2.0 * kPi / 3.0);
  EXPECT_TRUE(phi.allFinite());
}

#ifdef TERMINAL_EXACT_MATH_SAMPLES_PATH
TEST(GeneratedTerminalModelTest, ExactReplayAndDiagnosticSamplesMatchFrozenCppReference)
{
  std::ifstream stream(TERMINAL_EXACT_MATH_SAMPLES_PATH);
  ASSERT_TRUE(stream.good());
  std::size_t count = 0;
  ASSERT_TRUE(static_cast<bool>(stream >> count));
  ASSERT_GT(count, 0U);
  ASSERT_LT(count, 100U);
  const auto parameters = TerminalNominalModel::synthetic_development_parameters();
  for (std::size_t sample = 0; sample < count; ++sample) {
    SCOPED_TRACE(sample);
    std::vector<double> input(kInputDim);
    for (auto & value : input) {
      std::uint64_t bits = 0;
      ASSERT_TRUE(static_cast<bool>(stream >> std::hex >> bits));
      std::memcpy(&value, &bits, sizeof(value));
      ASSERT_TRUE(std::isfinite(value));
    }
    TerminalNominalState state;
    state.position_com_ned_m = Eigen::Map<const Eigen::Vector3d>(input.data());
    state.velocity_com_ned_mps = Eigen::Map<const Eigen::Vector3d>(input.data() + 3);
    state.orientation_body_frd_to_ned = Eigen::Quaterniond{input[6], input[7], input[8], input[9]};
    TerminalNominalControl previous;
    previous.collective_thrust_n = input[10];
    previous.body_rate_sp_frd_radps = Eigen::Map<const Eigen::Vector3d>(input.data() + 11);
    TerminalNominalControl control;
    control.collective_thrust_n = input[14];
    control.body_rate_sp_frd_radps = Eigen::Map<const Eigen::Vector3d>(input.data() + 15);
    TerminalDeckNode deck;
    deck.position_ned_m = Eigen::Map<const Eigen::Vector3d>(input.data() + 18);
    deck.velocity_ned_mps = Eigen::Map<const Eigen::Vector3d>(input.data() + 21);
    deck.orientation_deck_up_to_ned = Eigen::Quaterniond{input[24], input[25], input[26], input[27]};
    deck.angular_velocity_deck_radps = Eigen::Map<const Eigen::Vector3d>(input.data() + 28);
    deck.desired_contact_position_deck_m = Eigen::Map<const Eigen::Vector3d>(input.data() + 31);
    deck.desired_contact_velocity_deck_mps = Eigen::Map<const Eigen::Vector3d>(input.data() + 34);
    ASSERT_EQ(input, make_input(state, previous, control, deck, parameters));
    const auto expected = reference_output(state, previous, control, deck, parameters);
    const auto generated = call_casadi(terminal_all, terminal_all_work, input, kOutputDim);
    expect_same(generated, expected, 1e-9);
  }
  std::string extra;
  EXPECT_FALSE(static_cast<bool>(stream >> extra));
}
#endif

}  // namespace
}  // namespace aruco_precision_landing_cpp
