// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 37 cases selectively ported from 97fcc33f3c5ae32a223e8fa8ccd3e3756f1624ae.
#include "aruco_precision_landing_cpp/contact_relative_state.hpp"
#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include <Eigen/Geometry>

namespace aruco_precision_landing_cpp
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kAlgebraTolerance = 1.0e-9;
constexpr double kRotationTolerance = 1.0e-10;
void expect_absolute(const Eigen::Vector3d & actual, const Eigen::Vector3d & expected,
  double tolerance = kAlgebraTolerance)
{
  ASSERT_TRUE(actual.allFinite());
  ASSERT_TRUE(expected.allFinite());
  EXPECT_LE((actual - expected).cwiseAbs().maxCoeff(), tolerance);
}
ContactRelativeStateInput make_nominal_input()
{
  ContactRelativeStateInput input;
  input.geometry = ContactRelativeState::x500_marine_default_geometry();
  input.uav.position_ned_m = -input.geometry.uav_contact_reference_body_frd_m;
  input.deck.orientation_deck_up_to_ned = Eigen::Quaterniond(
    Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX()));
  input.uav.pose_valid = input.uav.twist_valid = true;
  input.deck.pose_valid = input.deck.twist_valid = true;
  input.uav.pose_sample_time_s = input.uav.twist_sample_time_s = 10.0;
  input.deck.pose_sample_time_s = input.deck.twist_sample_time_s = 10.0;
  input.timing.evaluation_time_s = 10.0;
  return input;
}
ContactRelativeStateInput make_moving_input()
{
  auto input = make_nominal_input();
  input.uav.position_ned_m = {0.3, -0.4, -0.7};
  input.deck.position_ned_m = {-0.2, 0.1, 0.3};
  input.uav.linear_velocity_origin_ned_mps = {0.2, 0.1, -0.05};
  input.deck.linear_velocity_origin_ned_mps = {-0.1, 0.04, 0.02};
  input.uav.angular_velocity_body_frd_radps = {0.1, -0.2, 0.3};
  input.deck.angular_velocity_ned_radps = {-0.05, 0.07, -0.09};
  input.uav.orientation_body_frd_to_ned = Eigen::Quaterniond(
    Eigen::AngleAxisd(0.3, Eigen::Vector3d{1, 2, 3}.normalized()));
  input.deck.orientation_deck_up_to_ned = Eigen::Quaterniond(
    Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitX()));
  input.geometry.deck_target_contact_reference_deck_m = {0.15, -0.25, 0.0};
  return input;
}
void expect_all_outputs_equal(const ContactRelativeStateOutput & a, const ContactRelativeStateOutput & b)
{
  expect_absolute(a.position_error_deck_m, b.position_error_deck_m);
  expect_absolute(a.inertial_relative_velocity_deck_mps, b.inertial_relative_velocity_deck_mps);
  expect_absolute(a.position_error_derivative_deck_mps, b.position_error_derivative_deck_mps);
  expect_absolute(a.attitude_error_rad, b.attitude_error_rad, kRotationTolerance);
  expect_absolute(a.angular_rate_error_deck_radps, b.angular_rate_error_deck_radps);
  for (std::size_t i = 0; i < 4; ++i) {
    const auto & x = a.support_points[i];
    const auto & y = b.support_points[i];
    expect_absolute(x.position_deck_m, y.position_deck_m);
    EXPECT_NEAR(x.signed_gap_m, y.signed_gap_m, kAlgebraTolerance);
    EXPECT_NEAR(x.normal_relative_velocity_mps, y.normal_relative_velocity_mps, kAlgebraTolerance);
    expect_absolute(x.tangential_relative_velocity_deck_mps, y.tangential_relative_velocity_deck_mps);
    EXPECT_EQ(x.footprint_contained, y.footprint_contained);
  }
}
void expect_support_equations(const ContactRelativeStateInput & input)
{
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid) << result.failure_reason;
  const Eigen::Matrix3d rb = input.uav.orientation_body_frd_to_ned.normalized().toRotationMatrix();
  const Eigen::Matrix3d rd = input.deck.orientation_deck_up_to_ned.normalized().toRotationMatrix();
  for (std::size_t i = 0; i < 4; ++i) {
    const Eigen::Vector3d arm = rb * input.geometry.support_points_body_frd_m[i];
    const Eigen::Vector3d rho = rd.transpose() * (input.uav.position_ned_m + arm - input.deck.position_ned_m);
    const Eigen::Vector3d uav_velocity = input.uav.linear_velocity_origin_ned_mps +
      (rb * input.uav.angular_velocity_body_frd_radps).cross(arm);
    const Eigen::Vector3d deck_velocity = input.deck.linear_velocity_origin_ned_mps +
      input.deck.angular_velocity_ned_radps.cross(rd * Eigen::Vector3d{rho.x(), rho.y(), 0.0});
    const Eigen::Vector3d expected = rd.transpose() * (uav_velocity - deck_velocity);
    const auto & actual = result.output.support_points[i];
    expect_absolute(actual.position_deck_m, rho);
    EXPECT_NEAR(actual.signed_gap_m, rho.z(), kAlgebraTolerance);
    EXPECT_NEAR(actual.normal_relative_velocity_mps, expected.z(), kAlgebraTolerance);
    expect_absolute(actual.tangential_relative_velocity_deck_mps, {expected.x(), expected.y(), 0.0});
  }
}
void expect_numeric_rejection(const ContactRelativeStateInput & input)
{
  const auto result = ContactRelativeState::compute(input);
  EXPECT_FALSE(result.valid);
  EXPECT_NE(result.failure, ContactRelativeStateFailure::kNone);
  EXPECT_FALSE(result.failure_reason.empty());
}
TEST(ContactRelativeStateTest, IdealFrdDeckUpAttitudeAndContactReferenceAreZero)
{
  const auto result = ContactRelativeState::compute(make_nominal_input());
  ASSERT_TRUE(result.valid) << result.failure_reason;
  expect_absolute(result.output.position_error_deck_m, Eigen::Vector3d::Zero());
  expect_absolute(result.output.inertial_relative_velocity_deck_mps, Eigen::Vector3d::Zero());
  EXPECT_LE(result.output.attitude_error_rad.norm(), kRotationTolerance);
  expect_absolute(result.output.angular_rate_error_deck_radps, Eigen::Vector3d::Zero());
}
TEST(ContactRelativeStateTest, IdentityRelativeRotationIsNotIdealSynchronization)
{
  auto input = make_nominal_input();
  input.deck.orientation_deck_up_to_ned = Eigen::Quaterniond::Identity();
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  EXPECT_NEAR(result.output.attitude_error_rad.norm(), kPi, kRotationTolerance);
}
TEST(ContactRelativeStateTest, QuaternionSignDoesNotChangeOutput)
{
  const auto input = make_moving_input();
  const auto original = ContactRelativeState::compute(input);
  ASSERT_TRUE(original.valid);
  for (int mask = 1; mask <= 3; ++mask) {
    auto changed = input;
    if (mask & 1) {changed.uav.orientation_body_frd_to_ned.coeffs() *= -1.0;}
    if (mask & 2) {changed.deck.orientation_deck_up_to_ned.coeffs() *= -1.0;}
    const auto result = ContactRelativeState::compute(changed);
    ASSERT_TRUE(result.valid);
    expect_all_outputs_equal(result.output, original.output);
  }
}
TEST(ContactRelativeStateTest, So3LogRoundTripsNearZeroAndNearPi)
{
  const Eigen::Vector3d axis = Eigen::Vector3d{1.0, -2.0, 3.0}.normalized();
  for (double angle : {0.0, 1e-11, 0.3, kPi - 1e-9, kPi, kPi + 1e-9}) {
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(angle, axis).toRotationMatrix();
    const Eigen::Vector3d log = ContactRelativeState::rotation_log(rotation);
    ASSERT_TRUE(log.allFinite());
    EXPECT_LE(log.norm(), kPi + 1e-15);
    const Eigen::Matrix3d back = log.norm() == 0.0 ? Eigen::Matrix3d::Identity() :
      Eigen::AngleAxisd(log.norm(), log.normalized()).toRotationMatrix();
    EXPECT_LE((back - rotation).norm(), kRotationTolerance);
  }
}
TEST(ContactRelativeStateTest, StaticHorizontalDeckHasExpectedFourSupportGaps)
{
  auto input = make_nominal_input();
  input.uav.position_ned_m.z() -= 1.0;
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  for (const auto & p : result.output.support_points) {
    EXPECT_NEAR(p.signed_gap_m, 1.0, kAlgebraTolerance);
    EXPECT_TRUE(p.footprint_contained);
    EXPECT_NEAR(p.normal_relative_velocity_mps, 0.0, kAlgebraTolerance);
    expect_absolute(p.tangential_relative_velocity_deck_mps, Eigen::Vector3d::Zero());
  }
}
TEST(ContactRelativeStateTest, PureUavTranslationHasExpectedRelativeVelocity)
{
  auto input = make_nominal_input();
  input.uav.linear_velocity_origin_ned_mps = {0.4, -0.2, 0.1};
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  expect_absolute(result.output.inertial_relative_velocity_deck_mps, {0.4, 0.2, -0.1});
  expect_support_equations(input);
}
TEST(ContactRelativeStateTest, PureUavRotationUsesOmegaCrossRAtContactReference)
{
  auto input = make_nominal_input();
  input.uav.angular_velocity_body_frd_radps = {0.3, 1.0, -0.4};
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  const Eigen::Vector3d velocity = input.uav.angular_velocity_body_frd_radps.cross(
    input.geometry.uav_contact_reference_body_frd_m);
  expect_absolute(result.output.inertial_relative_velocity_deck_mps, {velocity.x(), -velocity.y(), -velocity.z()});
  expect_support_equations(input);
}
TEST(ContactRelativeStateTest, DeckTranslationHasNegativeRelativeVelocitySign)
{
  auto input = make_nominal_input();
  input.deck.linear_velocity_origin_ned_mps = {0.3, -0.2, 0.1};
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  expect_absolute(result.output.inertial_relative_velocity_deck_mps, {-0.3, -0.2, 0.1});
  expect_support_equations(input);
}
TEST(ContactRelativeStateTest, DeckRotationAtNonzeroTouchdownOffsetUsesRigidVelocity)
{
  auto input = make_nominal_input();
  input.geometry.deck_target_contact_reference_deck_m = {0.5, -0.2, 0.0};
  input.deck.angular_velocity_ned_radps = {0.0, 0.0, 0.6};
  input.uav.position_ned_m = {0.5, 0.2, -0.227};
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  expect_absolute(result.output.position_error_deck_m, Eigen::Vector3d::Zero());
  expect_absolute(result.output.inertial_relative_velocity_deck_mps, {0.12, 0.3, 0.0});
  expect_support_equations(input);
}
TEST(ContactRelativeStateTest, PlaneProjectionVelocityDiffersFromLegacyOffPlaneArmByOmegaCrossHn)
{
  auto input = make_nominal_input();
  input.deck.angular_velocity_ned_radps = {0.5, -0.3, 0.2};
  input.uav.angular_velocity_body_frd_radps = {0.2, 0.4, -0.1};
  for (double height : {1.0, 0.0}) {
    input.uav.position_ned_m.z() = -0.227 - height;
    const auto result = ContactRelativeState::compute(input);
    ASSERT_TRUE(result.valid);
    const Eigen::Matrix3d rd = input.deck.orientation_deck_up_to_ned.toRotationMatrix();
    for (std::size_t i = 0; i < 4; ++i) {
      const auto & p = result.output.support_points[i];
      const Eigen::Vector3d arm = input.geometry.support_points_body_frd_m[i];
      const Eigen::Vector3d full_arm = input.uav.position_ned_m + arm;
      const Eigen::Vector3d legacy = rd.transpose() *
        (input.uav.angular_velocity_body_frd_radps.cross(arm) - input.deck.angular_velocity_ned_radps.cross(full_arm));
      Eigen::Vector3d actual = p.tangential_relative_velocity_deck_mps;
      actual.z() = p.normal_relative_velocity_mps;
      const Eigen::Vector3d delta = rd.transpose() * input.deck.angular_velocity_ned_radps.cross(height * rd.col(2));
      expect_absolute(actual - legacy, delta);
      if (height > 0.0) {EXPECT_GT((actual - legacy).norm(), 0.1);}
    }
    expect_support_equations(input);
  }
}
TEST(ContactRelativeStateTest, MovingProjectionCoordinatesAreNotAddedToMaterialVelocity)
{
  auto input = make_nominal_input();
  input.uav.linear_velocity_origin_ned_mps = {0.5, -0.25, 0.0};
  input.uav.position_ned_m.z() -= 2.0;
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  for (const auto & p : result.output.support_points) {
    expect_absolute(p.tangential_relative_velocity_deck_mps, {0.5, 0.25, 0.0});
  }
}
TEST(ContactRelativeStateTest, RotatingFrameTransportTermMatchesCentralDifference)
{
  const auto input = make_moving_input();
  const auto center = ContactRelativeState::compute(input);
  ASSERT_TRUE(center.valid);
  const Eigen::Vector3d omega_d = input.deck.orientation_deck_up_to_ned.conjugate() * input.deck.angular_velocity_ned_radps;
  expect_absolute(center.output.position_error_derivative_deck_mps,
    center.output.inertial_relative_velocity_deck_mps - omega_d.cross(center.output.position_error_deck_m));
  auto offset = [&](double dt) {
      auto shifted = input;
      shifted.uav.position_ned_m += input.uav.linear_velocity_origin_ned_mps * dt;
      shifted.deck.position_ned_m += input.deck.linear_velocity_origin_ned_mps * dt;
      const Eigen::Vector3d w = input.uav.angular_velocity_body_frd_radps;
      shifted.uav.orientation_body_frd_to_ned = input.uav.orientation_body_frd_to_ned *
        Eigen::Quaterniond(Eigen::AngleAxisd(w.norm() * dt, w.normalized()));
      const Eigen::Vector3d d = input.deck.angular_velocity_ned_radps;
      shifted.deck.orientation_deck_up_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(d.norm() * dt, d.normalized())) * input.deck.orientation_deck_up_to_ned;
      return ContactRelativeState::compute(shifted);
    };
  const double dt = 1e-5;
  const auto plus = offset(dt);
  const auto minus = offset(-dt);
  ASSERT_TRUE(plus.valid && minus.valid);
  expect_absolute((plus.output.position_error_deck_m - minus.output.position_error_deck_m) / (2 * dt),
    center.output.position_error_derivative_deck_mps, 2e-8);
}
void expect_axis_changes_footprint(const Eigen::Vector3d & axis, const Eigen::Vector3d & position)
{
  auto input = make_nominal_input();
  input.uav.position_ned_m = position;
  const auto before = ContactRelativeState::compute(input);
  ASSERT_TRUE(before.valid);
  for (const auto & p : before.output.support_points) {EXPECT_TRUE(p.footprint_contained);}
  input.uav.orientation_body_frd_to_ned = Eigen::Quaterniond(Eigen::AngleAxisd(0.6, axis));
  const auto after = ContactRelativeState::compute(input);
  ASSERT_TRUE(after.valid);
  bool changed = false;
  for (std::size_t i = 0; i < 4; ++i) {
    changed |= before.output.support_points[i].footprint_contained != after.output.support_points[i].footprint_contained;
  }
  EXPECT_TRUE(changed);
  expect_support_equations(input);
}
TEST(ContactRelativeStateTest, YawChangesFootprint) {expect_axis_changes_footprint(Eigen::Vector3d::UnitZ(), {1.04, 1.04, -0.227});}
TEST(ContactRelativeStateTest, RollChangesFootprint) {expect_axis_changes_footprint(Eigen::Vector3d::UnitX(), {0.0, -1.04, -0.227});}
TEST(ContactRelativeStateTest, PitchChangesFootprint) {expect_axis_changes_footprint(Eigen::Vector3d::UnitY(), {1.04, 0.0, -0.227});}
TEST(ContactRelativeStateTest, CommonInertialRigidTransformPreservesAllDeckRelativeQuantities)
{
  const auto input = make_moving_input();
  const auto original = ContactRelativeState::compute(input);
  ASSERT_TRUE(original.valid);
  const Eigen::Matrix3d r = Eigen::AngleAxisd(0.7, Eigen::Vector3d{1, -3, 2}.normalized()).toRotationMatrix();
  const Eigen::Vector3d t{2.0, -1.5, 0.8};
  auto other = input;
  other.uav.position_ned_m = r * input.uav.position_ned_m + t;
  other.deck.position_ned_m = r * input.deck.position_ned_m + t;
  other.uav.linear_velocity_origin_ned_mps = r * input.uav.linear_velocity_origin_ned_mps;
  other.deck.linear_velocity_origin_ned_mps = r * input.deck.linear_velocity_origin_ned_mps;
  other.deck.angular_velocity_ned_radps = r * input.deck.angular_velocity_ned_radps;
  other.uav.orientation_body_frd_to_ned = Eigen::Quaterniond(r) * input.uav.orientation_body_frd_to_ned;
  other.deck.orientation_deck_up_to_ned = Eigen::Quaterniond(r) * input.deck.orientation_deck_up_to_ned;
  const auto result = ContactRelativeState::compute(other);
  ASSERT_TRUE(result.valid);
  expect_all_outputs_equal(result.output, original.output);
  expect_support_equations(input);
  expect_support_equations(other);
}
TEST(ContactRelativeStateTest, RejectsNonFiniteQuaternionAndInvalidGeometry)
{
  auto input = make_nominal_input();
  input.uav.position_ned_m.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kNonFiniteInput);
  input = make_nominal_input();
  input.deck.orientation_deck_up_to_ned = Eigen::Quaterniond{0, 0, 0, 0};
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidQuaternion);
  for (double v : {0.0, -1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    input = make_nominal_input(); input.geometry.deck_half_length_x_m = v;
    EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidGeometry);
    input = make_nominal_input(); input.geometry.deck_half_width_y_m = v;
    EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidGeometry);
  }
}
TEST(ContactRelativeStateTest, NegativeGapIsValidGeometryNotInputFailure)
{
  auto input = make_nominal_input(); input.uav.position_ned_m.z() = 0.1;
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  for (const auto & p : result.output.support_points) {EXPECT_LT(p.signed_gap_m, 0.0);}
}
TEST(ContactRelativeStateTest, OutsideDeckTargetAndFootprintAreNotInvalidGeometry)
{
  auto input = make_nominal_input();
  input.geometry.deck_target_contact_reference_deck_m = {3.0, 0.0, 0.0};
  input.uav.position_ned_m.x() = 3.0;
  const auto result = ContactRelativeState::compute(input);
  ASSERT_TRUE(result.valid);
  for (const auto & p : result.output.support_points) {EXPECT_FALSE(p.footprint_contained);}
}
TEST(ContactRelativeStateTest, RejectsCallerInvalidSourceAndFutureTimestamp)
{
  for (int i = 0; i < 4; ++i) {
    auto input = make_nominal_input();
    bool * flags[] = {&input.uav.pose_valid, &input.uav.twist_valid, &input.deck.pose_valid, &input.deck.twist_valid};
    *flags[i] = false;
    EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidSource);
  }
  auto input = make_nominal_input();
  input.uav.pose_sample_time_s = 10.01;
  input.timing.maximum_time_skew_s = 0.02;
  input.timing.maximum_input_age_s = 0.02;
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kFutureTimestamp);
}
TEST(ContactRelativeStateTest, RejectsTimeMismatchStalenessAndCallerReportedRegression)
{
  auto input = make_nominal_input(); input.timing.maximum_time_skew_s = 0.01;
  input.uav.twist_sample_time_s = 10.02;
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kTimeMismatch);
  input = make_nominal_input(); input.timing.evaluation_time_s = 10.2; input.timing.maximum_input_age_s = 0.05;
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kStaleInput);
  input = make_nominal_input(); input.timing.caller_detected_time_regression = true;
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kTimeRegression);
}
TEST(ContactRelativeStateTest, PureFunctionCannotInferUnreportedCrossCallRegression)
{
  auto input = make_nominal_input(); ASSERT_TRUE(ContactRelativeState::compute(input).valid);
  input.timing.evaluation_time_s = 9.0;
  input.uav.pose_sample_time_s = input.uav.twist_sample_time_s = 9.0;
  input.deck.pose_sample_time_s = input.deck.twist_sample_time_s = 9.0;
  EXPECT_TRUE(ContactRelativeState::compute(input).valid);
  input.timing.caller_detected_time_regression = true;
  EXPECT_FALSE(ContactRelativeState::compute(input).valid);
}
TEST(ContactRelativeStateTest, DefaultSensorInputsAreNotQualified)
{
  ContactRelativeStateInput input;
  EXPECT_FALSE(input.uav.pose_valid); EXPECT_FALSE(input.uav.twist_valid);
  EXPECT_FALSE(input.deck.pose_valid); EXPECT_FALSE(input.deck.twist_valid);
  input.geometry = ContactRelativeState::x500_marine_default_geometry();
  EXPECT_FALSE(ContactRelativeState::compute(input).valid);
}
TEST(ContactRelativeStateTest, RejectsCoincidentSupportPoints)
{
  auto input = make_nominal_input(); input.geometry.support_points_body_frd_m.fill(Eigen::Vector3d{0, 0, 0.227});
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidGeometry);
}
TEST(ContactRelativeStateTest, RejectsCollinearSupportPoints)
{
  auto input = make_nominal_input();
  for (std::size_t i = 0; i < 4; ++i) {input.geometry.support_points_body_frd_m[i] = {double(i), 0, 0.227};}
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidGeometry);
}
TEST(ContactRelativeStateTest, RejectsDuplicateSupportPoints)
{
  auto input = make_nominal_input(); input.geometry.support_points_body_frd_m[1] = input.geometry.support_points_body_frd_m[0];
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidGeometry);
}
TEST(ContactRelativeStateTest, RejectsUnsupportedNonplanarSupportLayout)
{
  auto input = make_nominal_input(); input.geometry.support_points_body_frd_m[1].z() += 0.01;
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidGeometry);
}
TEST(ContactRelativeStateTest, RejectsOffPlaneReferencePoints)
{
  auto input = make_nominal_input(); input.geometry.deck_target_contact_reference_deck_m.z() = 0.01;
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidGeometry);
  input = make_nominal_input(); input.geometry.uav_contact_reference_body_frd_m.z() = 0.0;
  EXPECT_EQ(ContactRelativeState::compute(input).failure, ContactRelativeStateFailure::kInvalidGeometry);
}
TEST(ContactRelativeStateTest, RotationLogRejectsNonFiniteMatrix)
{
  Eigen::Matrix3d m = Eigen::Matrix3d::Identity(); m(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(ContactRelativeState::rotation_log(m).allFinite());
  m(0, 0) = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(ContactRelativeState::rotation_log(m).allFinite());
}
TEST(ContactRelativeStateTest, RotationLogRejectsNonOrthogonalMatrix)
{
  Eigen::Matrix3d m = Eigen::Matrix3d::Identity(); m(0, 1) = 0.2;
  EXPECT_FALSE(ContactRelativeState::rotation_log(m).allFinite());
  EXPECT_FALSE(ContactRelativeState::rotation_log(2.0 * Eigen::Matrix3d::Identity()).allFinite());
  EXPECT_FALSE(ContactRelativeState::rotation_log(Eigen::Matrix3d::Zero()).allFinite());
}
TEST(ContactRelativeStateTest, RotationLogRejectsReflection)
{
  Eigen::Matrix3d m = Eigen::Matrix3d::Identity(); m(2, 2) = -1.0;
  EXPECT_FALSE(ContactRelativeState::rotation_log(m).allFinite());
}
TEST(ContactRelativeStateTest, FinitePositionDifferenceOverflowIsRejected)
{
  auto input = make_nominal_input(); input.uav.position_ned_m.x() = 1.7e308; input.deck.position_ned_m.x() = -1.7e308;
  expect_numeric_rejection(input);
}
TEST(ContactRelativeStateTest, FiniteVelocityDifferenceOverflowIsRejected)
{
  auto input = make_nominal_input(); input.uav.linear_velocity_origin_ned_mps.x() = 1.7e308;
  input.deck.linear_velocity_origin_ned_mps.x() = -1.7e308; expect_numeric_rejection(input);
}
TEST(ContactRelativeStateTest, FiniteCrossProductOverflowIsRejected)
{
  auto input = make_nominal_input(); input.uav.linear_velocity_origin_ned_mps.x() = 1.7e308;
  input.uav.angular_velocity_body_frd_radps.y() = 1.7e308; expect_numeric_rejection(input);
}
TEST(ContactRelativeStateTest, FiniteTransportOverflowIsRejected)
{
  auto input = make_nominal_input(); input.uav.position_ned_m.x() = 100.0;
  input.deck.angular_velocity_ned_radps.z() = 1e308; expect_numeric_rejection(input);
}
TEST(ContactRelativeStateTest, FiniteSupportOnlyVelocityOverflowIsRejected)
{
  auto input = make_nominal_input();
  for (auto & p : input.geometry.support_points_body_frd_m) {p.y() *= 100.0;}
  input.uav.angular_velocity_body_frd_radps.z() = 1e308; expect_numeric_rejection(input);
}
TEST(ContactRelativeStateTest, FiniteAngularRateDifferenceOverflowIsRejected)
{
  auto input = make_nominal_input(); input.uav.angular_velocity_body_frd_radps.z() = 1.7e308;
  input.deck.angular_velocity_ned_radps.z() = -1.7e308; expect_numeric_rejection(input);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
