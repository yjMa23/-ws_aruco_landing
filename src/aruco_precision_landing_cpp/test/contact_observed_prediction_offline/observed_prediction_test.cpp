// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "observed_prediction.hpp"
#include <gtest/gtest.h>

namespace op = observed_prediction_offline;
namespace
{
op::Origin origin()
{
  op::Origin x; x.epoch = 1; x.sequence = 20;
  x.observation_time = x.origin_time = x.publish_time = x.receive_time = 1001.;
  x.valid = x.supported = true; return x;
}
std::vector<op::Mean> coarse()
{
  op::Mean first; first.v = {.1, -.02, .03}; first.a = {.02, -.03, .01};
  first.q = Eigen::Quaterniond(Eigen::AngleAxisd(.1, Eigen::Vector3d::UnitX()));
  first.w = {.03, -.01, .02}; first.alpha = {.04, .03, -.02};
  std::vector<op::Mean> result{first};
  for (int j = 1; j <= 20; ++j) {result.push_back(op::advance(result.back(), .05)); result.back().tau = j * .05;}
  return result;
}
std::array<op::Bounds, 21> bounds()
{
  std::array<op::Bounds, 21> result;
  for (int j = 0; j <= 20; ++j) {result[j] = {.052 + j * .002, .25 + j * .002, .013 + j * .002, .055 + j * .002};}
  return result;
}
}

TEST(ObservedPrediction, ActualPiecewiseExpPreservesCoarseAndAllEndpoints)
{
  const auto c = coarse(); const auto b = bounds(); const auto p = op::build(origin(), c, b);
  ASSERT_TRUE(p.accepted); EXPECT_EQ(p.dense.size(), 201U); EXPECT_EQ(p.endpoints.size(), 20U);
  for (int j = 0; j <= 20; ++j) {
    EXPECT_EQ(op::difference(p.dense[j * 10].mean, c[j]), 0.);
    EXPECT_EQ(p.dense[j * 10].error.p, b[j].p);
  }
  const auto single = (op::rotation_exp(c[0].w + .5 * c[0].alpha) * c[0].q).normalized();
  EXPECT_GT((single.coeffs() - c[20].q.coeffs()).norm(), 1e-6);
  for (const auto & endpoint : p.endpoints) {EXPECT_EQ(endpoint.reason, "ROBUST_GAP_NECESSARY_SET_EMPTY");}
}
TEST(ObservedPrediction, OffgridFormulaAndReportedOmegaIsNotQuaternionDerivative)
{
  const auto c = coarse(); const auto b = bounds(); const double d = .02;
  const auto x = op::continuous_bounds(c[0], c[1], b[0], b[1], d);
  EXPECT_NEAR(x.p, (.03 * b[0].p + .02 * b[1].p) / .05 + .5 * (5. + c[0].a.norm()) * .02 * .03 + 2e-12, 1e-15);
  EXPECT_NEAR(x.v, std::min(b[0].v + (5. + c[0].a.norm()) * .02, b[1].v + (5. + c[0].a.norm()) * .03) + 2e-12, 1e-15);
  const auto first = op::build(origin(), c, b); const auto second = op::build(origin(), c, b);
  for (int k = 0; k <= 200; ++k) {
    EXPECT_EQ(op::difference(first.dense[k].mean, second.dense[k].mean), 0.);
    EXPECT_EQ(first.dense[k].error.r, second.dense[k].error.r);
  }
}
TEST(ObservedPrediction, RejectsNaNStaleUnknownUnsupportedOodAndBadSuffix)
{
  const auto c = coarse(); const auto b = bounds();
  auto input = origin(); input.artifact_sha = std::string(64, 'a');
  auto p = op::build(input, c, b); EXPECT_EQ(p.reason, "UNKNOWN_ARTIFACT_OR_QUALIFICATION"); EXPECT_TRUE(p.dense.empty());
  input = origin(); input.observation_time -= .0001;
  EXPECT_EQ(op::build(input, c, b).reason, "STALE_OBSERVATION");
  input = origin(); input.supported = false;
  p = op::build(input, c, b); EXPECT_EQ(p.trusted_horizon, 0.); EXPECT_EQ(p.endpoints.size(), 20U);
  input = origin(); input.tail_or_ood = true;
  EXPECT_EQ(op::build(input, c, b).reason, "OOD_OR_FRAME_CLOCK_IDENTITY");
  auto bad = c; bad.back().p[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(op::build(origin(), bad, b).reason, "NONFINITE_UNIT_OR_GRID");
  bad = c; bad.back().p[0] += .001;
  EXPECT_EQ(op::build(origin(), bad, b).reason, "COARSE_MEAN_MISMATCH");
  bad = c; for (auto & m : bad) {m.v[0] += 3.; m.p[0] += 3. * m.tau;}
  EXPECT_EQ(op::build(origin(), bad, b).reason, "MEAN_OR_BALL_OUTSIDE_WHOLE_MOTION");
}
TEST(ObservedPrediction, RightAnchorUsesActualGeodesicAndEuclideanCenterOffsets)
{
  const auto c = coarse(); const auto b = bounds(); auto right = c[1];
  const Eigen::Vector3d delta = 3e-12 * Eigen::Vector3d(1., 1., 1.).normalized();
  right.q = (op::rotation_exp(delta) * right.q).normalized();
  right.p.array() += .8e-12;
  const auto offset = op::right_anchor_error(c[0], right);
  EXPECT_GT(offset.r, 2e-12); EXPECT_GT(offset.p, 1e-12);
  auto smaller_right = b[1]; smaller_right.r = .001; smaller_right.p = .001;
  const auto actual = op::continuous_bounds(c[0], right, b[0], smaller_right, .049);
  const auto without = op::continuous_bounds(c[0], c[1], b[0], smaller_right, .049);
  EXPECT_GE(actual.r - without.r, .99 * offset.r);
  EXPECT_GE(actual.p - without.p, .97 * offset.p);
}
