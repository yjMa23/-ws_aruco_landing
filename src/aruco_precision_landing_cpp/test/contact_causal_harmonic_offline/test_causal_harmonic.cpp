// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "causal_harmonic.hpp"
#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include <Eigen/Eigenvalues>

namespace c = aruco_precision_landing_cpp::causal_harmonic_offline;
namespace
{
Eigen::Quaterniond rotation(const Eigen::Vector3d & angle)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(3.14159265358979323846, Eigen::Vector3d::UnitX()) *
    Eigen::AngleAxisd(angle[0], Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(angle[1], Eigen::Vector3d::UnitX()) *
    Eigen::AngleAxisd(angle[2], Eigen::Vector3d::UnitY()));
}
c::Observation observation(double t, bool noise = false)
{
  c::Observation out;
  out.time_s = 1000. + t;
  out.body_position = Eigen::Vector3d(.2 * t, -.1 * t, -5.);
  const Eigen::Vector3d deck(.4 + .03 * t, -.2 + .02 * t, .1 + .08 * std::sin(.7 * t - .3));
  out.relative_position = deck - out.body_position;
  out.deck_rotation = rotation({.4 + .06 * std::sin(.7 * t + .2), .025 * std::sin(.7 * t + .6), -.03 * std::cos(.7 * t - .4)});
  if (noise) {
    for (int i = 0; i < 3; ++i) {out.relative_position[i] += .001 * std::sin(1.13 * t + i);}
  }
  return out;
}
c::Anchor anchor(double t)
{
  c::Anchor out;
  out.time_s = 1000. + t; out.position = Eigen::Vector3d(.2 * t, -.1 * t, -5.);
  out.velocity = Eigen::Vector3d(.2, -.1, 0.);
  out.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(.25, Eigen::Vector3d(1., 2., -1.).normalized()));
  out.omega = Eigen::Vector3d(.04, -.03, .02);
  return out;
}
Eigen::Vector3d log(const Eigen::Quaterniond & q)
{
  const Eigen::AngleAxisd a(q); return a.axis() * a.angle();
}
}

TEST(CausalHarmonic, GeneralYawNoiselessPoseAndVelocity)
{
  c::Estimator estimator;
  for (int k = 0; k <= 600; ++k) {const auto o = observation(k * .05); ASSERT_EQ(estimator.update(o, o.time_s), c::UpdateStatus::kAccepted);}
  const auto fit = estimator.fit(1030.); ASSERT_TRUE(fit);
  const auto a = anchor(30.);
  for (double tau : {0., .05, .25, 1.}) {
    const auto point = c::Estimator::predict(*fit, tau, a); ASSERT_TRUE(point);
    const auto truth = observation(30. + tau);
    const Eigen::Matrix3d u = Eigen::AngleAxisd(tau * a.omega.norm(), a.omega.normalized()).toRotationMatrix() * a.rotation.toRotationMatrix();
    const Eigen::Vector3d deck = truth.relative_position + truth.body_position;
    const Eigen::Vector3d relative = u.transpose() * (deck - a.position - tau * a.velocity);
    EXPECT_LT((point->position - relative).norm(), 1e-7);
    EXPECT_LT(log(point->rotation.conjugate() * Eigen::Quaterniond(u.transpose() * truth.deck_rotation.toRotationMatrix())).norm(), 1e-7);
    EXPECT_LT((point->chart.segment<3>(3) - Eigen::Vector3d(.03, .02, .056 * std::cos(.7 * (30. + tau) - .3))).norm(), 1e-7);
    EXPECT_TRUE(point->grid_motion_valid);
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<c::Shape>(point->shape).eigenvalues().minCoeff(), 0.);
    EXPECT_GT(std::abs(point->shape(0, 3)), 1e-12);
  }
}

TEST(CausalHarmonic, RelativeMapDerivativesWithRotatingReference)
{
  c::State initial; initial << 1., 2., -1., .2, -.1, .05, .3, .06, -.07, .2, .1, -.15;
  Eigen::Matrix<double, 6, 1> second; second << .02, -.03, .04, .03, -.02, .01;
  const auto a = anchor(0.);
  const auto value = [&](double t) {
      c::State x = initial;
      x.head<3>() += t * initial.segment<3>(3) + .5 * t * t * second.head<3>();
      x.segment<3>(3) += t * second.head<3>();
      x.segment<3>(6) += t * initial.tail<3>() + .5 * t * t * second.tail<3>();
      x.tail<3>() += t * second.tail<3>();
      return c::relative_from_chart(x, second, a, t);
    };
  const double t = .4, h = 1e-5; const auto p = value(t), lo = value(t - h), hi = value(t + h);
  EXPECT_LT(((hi.position - lo.position) / (2. * h) - p.velocity).norm(), 1e-7);
  EXPECT_LT(((hi.velocity - lo.velocity) / (2. * h) - p.acceleration).norm(), 1e-7);
  const Eigen::Vector3d omega = log(hi.rotation * lo.rotation.conjugate()) / (2. * h);
  EXPECT_LT((omega - p.omega).norm(), 1e-7);
  EXPECT_LT(((hi.omega - lo.omega) / (2. * h) - p.alpha).norm(), 1e-7);
}

TEST(CausalHarmonic, JointJacobianMatchesRightRotationDifference)
{
  c::State x; x << 1., 2., -1., .2, -.1, .05, .3, .06, -.07, .2, .1, -.15;
  const auto a = anchor(0.); const auto second = Eigen::Matrix<double, 6, 1>::Zero();
  const auto origin = c::relative_from_chart(x, second, a, .4); const auto j = c::relative_jacobian(x, a, .4);
  for (int k = 0; k < 12; ++k) {
    auto xp = x, xm = x; xp[k] += 1e-6; xm[k] -= 1e-6;
    const auto p = c::relative_from_chart(xp, second, a, .4), m = c::relative_from_chart(xm, second, a, .4);
    c::State difference;
    difference << p.position - m.position, p.velocity - m.velocity,
      log(origin.rotation.conjugate() * p.rotation) - log(origin.rotation.conjugate() * m.rotation), p.omega - m.omega;
    EXPECT_LT((difference / 2e-6 - j.col(k)).norm(), 1e-6) << k;
  }
}

TEST(CausalHarmonic, SharedAffineOdometryBiasCancelsJointPrediction)
{
  c::Estimator original, biased;
  const Eigen::Vector3d b(20., -10., 3.), drift(.005, -.003, .002);
  for (int k = 0; k <= 300; ++k) {
    auto o = observation(k * .05, true); original.update(o, o.time_s);
    o.body_position += b + drift * o.time_s; biased.update(o, o.time_s);
  }
  const auto f = original.fit(1015.), g = biased.fit(1015.); ASSERT_TRUE(f); ASSERT_TRUE(g);
  auto a = anchor(15.), shifted = a; shifted.position += b + drift * a.time_s; shifted.velocity += drift;
  for (double tau : {0., .25, 1.}) {
    const auto p = c::Estimator::predict(*f, tau, a), q = c::Estimator::predict(*g, tau, shifted); ASSERT_TRUE(p); ASSERT_TRUE(q);
    EXPECT_LT((p->position - q->position).norm(), 1e-7); EXPECT_LT((p->velocity - q->velocity).norm(), 1e-7);
    EXPECT_LT((p->shape - q->shape).norm(), 1e-9);
  }
}

TEST(CausalHarmonic, FutureSamplesDoNotMutateIssuedSnapshot)
{
  c::Estimator estimator;
  for (int k = 0; k <= 100; ++k) {const auto o = observation(k * .05, true); estimator.update(o, o.time_s);}
  const auto fit = estimator.fit(1005.); ASSERT_TRUE(fit); const auto a = anchor(5.);
  const auto before = c::Estimator::predict(*fit, .25, a); ASSERT_TRUE(before);
  for (int k = 101; k <= 130; ++k) {auto o = observation(k * .05); o.relative_position.array() += 100.; estimator.update(o, o.time_s);}
  EXPECT_FALSE(estimator.fit(1005.));
  const auto after = c::Estimator::predict(*fit, .25, a); ASSERT_TRUE(after);
  EXPECT_EQ((before->position - after->position).norm(), 0.); EXPECT_EQ((before->shape - after->shape).norm(), 0.);
}

TEST(CausalHarmonic, InvalidInputsDoNotCorruptHistory)
{
  c::Estimator estimator; auto o = observation(0.); EXPECT_EQ(estimator.update(o, o.time_s), c::UpdateStatus::kAccepted);
  EXPECT_EQ(estimator.update(o, o.time_s), c::UpdateStatus::kNonMonotonic);
  o = observation(.05); EXPECT_EQ(estimator.update(o, o.time_s - .001), c::UpdateStatus::kInvalid);
  o.relative_position[0] = std::numeric_limits<double>::quiet_NaN(); EXPECT_EQ(estimator.update(o, o.time_s), c::UpdateStatus::kInvalid);
  o = observation(.05); o.deck_rotation.coeffs() *= 2.; EXPECT_EQ(estimator.update(o, o.time_s), c::UpdateStatus::kInvalid);
  o = observation(.05); o.deck_rotation = rotation({.2, .5, .1}); EXPECT_EQ(estimator.update(o, o.time_s), c::UpdateStatus::kChartOutside);
  EXPECT_EQ(estimator.size(), 1U); EXPECT_FALSE(estimator.fit(1000.));
}

TEST(CausalHarmonic, LongLossRecapturesAndAgeExpires)
{
  c::Estimator estimator;
  for (int k = 0; k < 30; ++k) {auto o = observation(k * .05); estimator.update(o, o.time_s);}
  EXPECT_FALSE(estimator.fit(1002.451));
  auto o = observation(4.); EXPECT_EQ(estimator.update(o, o.time_s), c::UpdateStatus::kRecaptured);
  EXPECT_EQ(estimator.generation(), 1U); EXPECT_EQ(estimator.size(), 1U); EXPECT_FALSE(estimator.fit(1004.));
  for (int k = 1; k < 20; ++k) {o = observation(4. + k * .05); estimator.update(o, o.time_s);}
  EXPECT_TRUE(estimator.fit(o.time_s));
}

TEST(CausalHarmonic, SingularProxyAndWrongAnchorRejected)
{
  c::Fit f; f.samples = 20; f.origin_s = 1000.;
  for (int i = 0; i < 6; ++i) {f.models[i].emplace_back(); f.models[i].back().weight = 1.;
    f.models[i].back().frequency = i < 2 ? 0. : .7; f.variance[i] = .001;}
  const auto a = anchor(0.); EXPECT_FALSE(c::Estimator::predict(f, .5, a));
  auto wrong = a; wrong.time_s += .1; EXPECT_FALSE(c::Estimator::predict(f, .5, wrong));
  EXPECT_FALSE(c::Estimator::predict(f, -1., a));
}

TEST(CausalHarmonic, SharedYawFrameLeavesRelativeStateInvariant)
{
  c::Estimator original, rotated;
  const Eigen::Quaterniond q(Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitZ()));
  for (int k = 0; k <= 300; ++k) {
    auto o = observation(k * .05, true); original.update(o, o.time_s);
    o.relative_position = q * o.relative_position; o.body_position = q * o.body_position;
    o.deck_rotation = q * o.deck_rotation; rotated.update(o, o.time_s);
  }
  const auto f = original.fit(1015.), g = rotated.fit(1015.); ASSERT_TRUE(f); ASSERT_TRUE(g);
  auto a = anchor(15.), b = a; b.position = q * a.position; b.velocity = q * a.velocity;
  b.rotation = q * a.rotation; b.omega = q * a.omega;
  for (double tau : {0., .25, 1.}) {
    const auto p = c::Estimator::predict(*f, tau, a), r = c::Estimator::predict(*g, tau, b); ASSERT_TRUE(p); ASSERT_TRUE(r);
    EXPECT_LT((p->position - r->position).norm(), 1e-7); EXPECT_LT((p->velocity - r->velocity).norm(), 1e-7);
    EXPECT_LT(log(p->rotation.conjugate() * r->rotation).norm(), 1e-7); EXPECT_LT((p->omega - r->omega).norm(), 1e-7);
    EXPECT_LT((p->shape - r->shape).norm(), 1e-9);
  }
}

TEST(CausalHarmonic, NonalignedArrivalAgeUsesCaptureTimes)
{
  c::Estimator estimator; double latest = 0.;
  for (int k = 0; k <= 200; ++k) {
    latest = k * .05 + (k % 3) * .001;
    const auto o = observation(latest);
    EXPECT_EQ(estimator.update(o, o.time_s + .071 + (k % 2) * .003), c::UpdateStatus::kAccepted);
  }
  const double now = latest + .073; const auto fit = estimator.fit(1000. + now); ASSERT_TRUE(fit);
  EXPECT_NEAR(fit->age_s, .073, 1e-12); const auto a = anchor(now);
  const auto p = c::Estimator::predict(*fit, .3, a); ASSERT_TRUE(p);
  const auto truth = observation(now + .3); const Eigen::Vector3d deck = truth.relative_position + truth.body_position;
  const Eigen::Matrix3d u = Eigen::AngleAxisd(.3 * a.omega.norm(), a.omega.normalized()).toRotationMatrix() * a.rotation.toRotationMatrix();
  EXPECT_LT((p->position - u.transpose() * (deck - a.position - .3 * a.velocity)).norm(), 1e-7);
}
