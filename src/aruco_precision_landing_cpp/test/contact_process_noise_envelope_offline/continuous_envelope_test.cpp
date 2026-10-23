// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "continuous_envelope.hpp"
namespace pe = aruco_precision_landing_cpp::process_noise_envelope;
namespace ss = aruco_precision_landing_cpp::singer_source;
namespace op = observed_prediction_offline;
namespace
{
ss::Frame frame(double vx = .1)
{
  ss::Frame f; f.valid = f.supported = true; f.status = 1; f.age = 0.; f.accepted_count = 20;
  op::Mean m; m.q = Eigen::Quaterniond(0., 1., 0., 0.); m.v.x() = vx;
  m.a << .01, .02, -.03; m.w << .5, .4, 0.; m.alpha << .3, -.2, .1;
  f.coarse.push_back(m);
  for (int j = 1; j <= 20; ++j) {
    m = ss::flow(m, .05); m.tau = j * .05; f.coarse.push_back(m);
  }
  return f;
}
}
TEST(ProcessNoiseEnvelope, PreservesEveryFrozenAnchorAndKeepsH0)
{
  const auto f = frame(); const auto e = pe::build(f); const auto original = ss::dense(f.coarse);
  ASSERT_TRUE(e.conditional_domain_pass) << e.reason;
  ASSERT_EQ(e.anchors.size(), 201u); ASSERT_EQ(e.motion_margins.size(), 200u);
  EXPECT_EQ(e.trusted_horizon, 0.);
  for (int k = 0; k <= 200; ++k) {
    EXPECT_EQ(op::difference(original[k], e.anchors[k].mean), 0.);
    EXPECT_EQ(e.anchors[k].error.p, pe::kBounds[k].p);
    EXPECT_EQ(e.anchors[k].error.v, pe::kBounds[k].v);
    EXPECT_EQ(e.anchors[k].error.r, pe::kBounds[k].r);
    EXPECT_EQ(e.anchors[k].error.w, pe::kBounds[k].w);
  }
  for (int k = 0; k < 200; ++k) {
    const auto L = pe::conditional_bounds(f.coarse, k, pe::kBounds[k], pe::kBounds[k+1], 0.);
    const auto R = pe::conditional_bounds(f.coarse, k, pe::kBounds[k], pe::kBounds[k+1], .005);
    EXPECT_EQ(L.p, pe::kBounds[k].p); EXPECT_EQ(R.p, pe::kBounds[k+1].p);
    EXPECT_EQ(L.v, pe::kBounds[k].v); EXPECT_EQ(R.v, pe::kBounds[k+1].v);
    EXPECT_EQ(L.r, pe::kBounds[k].r); EXPECT_EQ(R.r, pe::kBounds[k+1].r);
    EXPECT_EQ(L.w, pe::kBounds[k].w); EXPECT_EQ(R.w, pe::kBounds[k+1].w);
  }
}
TEST(ProcessNoiseEnvelope, NoncommutingOrientationUsesOriginalCoarseCell)
{
  const auto f = frame();
  const auto actual = pe::cell_flow(f.coarse, 7, .0025);
  const auto expected = ss::flow(f.coarse[0], 7*.005+.0025);
  const auto wrong_rebased = ss::flow(ss::flow(f.coarse[0], .035), .0025);
  EXPECT_LT((actual.q.coeffs()-expected.q.coeffs()).norm(), 1e-14);
  EXPECT_GT((actual.q.coeffs()-wrong_rebased.q.coeffs()).norm(), 1e-10);
  EXPECT_NEAR(pe::cell_flow(f.coarse, 199, .0025).tau, .9975, 1e-15);
  EXPECT_LT(op::difference(pe::cell_flow(f.coarse, 199, .005), f.coarse.back()), 1e-12);
}
TEST(ProcessNoiseEnvelope, AllAnchorsCanPassWhileWholeCellFails)
{
  auto f = frame(1.87);
  for (auto & m : f.coarse) {m.a.setZero(); m.p = Eigen::Vector3d(1.87*m.tau,0.,0.); m.v = Eigen::Vector3d(1.87,0.,0.);}
  for (int k = 0; k <= 200; ++k) {ASSERT_LT(1.87+pe::kBounds[k].v, 2.);}
  const auto e = pe::build(f);
  EXPECT_FALSE(e.conditional_domain_pass); EXPECT_EQ(e.trusted_horizon, 0.);
  EXPECT_EQ(e.motion_margins.size(), 200u); EXPECT_LT(e.motion_margins.back()[0], 0.);
}
TEST(ProcessNoiseEnvelope, UnsupportedStaleAndBadLastAnchorCannotPass)
{
  for (int which = 0; which < 7; ++which) {
    auto f = frame();
    if (which == 0) {f.valid = false;}
    if (which == 1) {f.supported = false;}
    if (which == 2) {f.status = 0;}
    if (which == 3) {f.age = .000001;}
    if (which == 4) {f.accepted_count = 19;}
    if (which == 5) {f.coarse.back().p.z() += .001;}
    if (which == 6) {f.coarse.back().q.coeffs() *= 2.;}
    const auto e = pe::build(f); EXPECT_FALSE(e.conditional_domain_pass);
    EXPECT_EQ(e.trusted_horizon, 0.); EXPECT_TRUE(e.anchors.empty());
  }
}
TEST(ProcessNoiseEnvelope, InvalidCellsTimesAndBoundsAreRejected)
{
  const auto f = frame();
  for (int k : {-1, 200}) {EXPECT_THROW(pe::cell_flow(f.coarse, k, .0025), std::invalid_argument);}
  for (double s : {-.001, .006, std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_THROW(pe::conditional_bounds(f.coarse, 0, pe::kBounds[0], pe::kBounds[1], s), std::invalid_argument);
  }
  auto b = pe::kBounds[0]; b.p = -1.;
  EXPECT_THROW(pe::conditional_bounds(f.coarse, 0, b, pe::kBounds[1], .0025), std::invalid_argument);
  b = pe::kBounds[0]; b.w = std::numeric_limits<double>::infinity();
  EXPECT_THROW(pe::conditional_bounds(f.coarse, 0, b, pe::kBounds[1], .0025), std::invalid_argument);
}
