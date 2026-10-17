// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "continuous_source.hpp"
namespace sc = aruco_precision_landing_cpp::singer_continuous;
namespace op = observed_prediction_offline;
namespace
{
op::Origin origin()
{
  op::Origin o; o.epoch = o.sequence = 1; o.valid = o.supported = true;
  o.observation_time = o.origin_time = o.publish_time = o.receive_time = 1000.;
  o.artifact_sha = sc::kArtifact; o.qualification_sha = sc::kQualification; return o;
}
std::vector<op::Mean> curve(double vx = .1)
{
  op::Mean m; m.v.x() = vx; m.a << .01, .02, -.03;
  m.q = Eigen::Quaterniond(0., 1., 0., 0.);
  std::vector<op::Mean> out{m};
  for (int j = 1; j <= 20; ++j) {m = sc::ss::flow(m, .05); m.tau = j * .05; out.push_back(m);}
  return out;
}
}
TEST(SingerContinuousBuilder, FrozenAnchorsAndAllCellsRemainDistinctFromOldCA)
{
  const auto c = curve(); const auto p = sc::build(origin(), c);
  ASSERT_TRUE(p.accepted) << p.reason; ASSERT_EQ(p.dense.size(), 201u);
  EXPECT_EQ(p.trusted_horizon, 1.);
  for (int j = 0; j <= 20; ++j) {
    EXPECT_EQ(op::difference(p.dense[j * 10].mean, c[j]), 0.);
    EXPECT_EQ(p.dense[j * 10].error.p, sc::kBounds[j].p);
    EXPECT_EQ(p.dense[j * 10].error.v, sc::kBounds[j].v);
    EXPECT_EQ(p.dense[j * 10].error.r, sc::kBounds[j].r);
    EXPECT_EQ(p.dense[j * 10].error.w, sc::kBounds[j].w);
  }
  EXPECT_GT((p.dense[1].mean.a - op::advance(c[0], .005).a).norm(), 0.);
  for (const auto & e : p.endpoints) {EXPECT_GT(e.position_radius, .005);}
}
TEST(SingerContinuousBuilder, FullSuffixAndCAVelocityCannotAcquireQualification)
{
  auto c = curve(); c.back().p.x() += .001; auto p = sc::build(origin(), c);
  EXPECT_FALSE(p.accepted); EXPECT_EQ(p.trusted_horizon, 0.); EXPECT_TRUE(p.dense.empty());
  EXPECT_EQ(p.endpoints.size(), 20u);
  c = curve(); for (int j = 1; j <= 20; ++j) {c[j] = op::advance(c[j - 1], .05); c[j].tau = j * .05;}
  EXPECT_FALSE(sc::build(origin(), c).accepted);
}
TEST(SingerContinuousBuilder, InvalidUnsupportedStaleAndOldEvidenceRemainH0)
{
  for (int which = 0; which < 7; ++which) {
    auto o = origin();
    if (which == 0) {o.valid = false;}
    if (which == 1) {o.supported = false;}
    if (which == 2) {o.observation_time -= .001;}
    if (which == 3) {o.artifact_sha = op::kArtifactSha;}
    if (which == 4) {o.qualification_sha = op::kQualificationSha;}
    if (which == 5) {o.tail_or_ood = true;}
    if (which == 6) {o.clock = "ROS";}
    const auto p = sc::build(o, curve()); EXPECT_FALSE(p.accepted); EXPECT_EQ(p.trusted_horizon, 0.);
    EXPECT_TRUE(p.dense.empty()); for (const auto & e : p.endpoints) {EXPECT_EQ(e.reason, p.reason);}
  }
}
TEST(SingerContinuousBuilder, WholeCellBoundRejectsCurveWhoseAllAnchorsPass)
{
  auto c = curve(1.8); for (auto & m : c) {m.a.setZero(); m.p = Eigen::Vector3d(1.8 * m.tau, 0., 0.); m.v = Eigen::Vector3d(1.8, 0., 0.);}
  for (int j = 0; j <= 20; ++j) {ASSERT_LT(c[j].v.norm() + sc::kBounds[j].v, 2.);}
  const auto p = sc::build(origin(), c); EXPECT_FALSE(p.accepted);
  EXPECT_EQ(p.reason, "CONTINUOUS_BALL_OUTSIDE_WHOLE_MOTION");
}
TEST(SingerContinuousBuilder, NonfiniteNonunitAndOverflowSuffixFailClosed)
{
  for (int which = 0; which < 4; ++which) {
    auto c = curve();
    if (which == 0) {c.back().q.coeffs() *= 2.;}
    if (which == 1) {c.back().p.x() = NAN;}
    if (which == 2) {c.back().a.x() = 1e300;}
    if (which == 3) {c.pop_back();}
    const auto p = sc::build(origin(), c); EXPECT_FALSE(p.accepted); EXPECT_TRUE(p.dense.empty());
  }
}
