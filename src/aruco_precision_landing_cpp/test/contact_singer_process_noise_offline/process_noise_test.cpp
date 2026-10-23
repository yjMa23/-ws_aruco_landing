// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "process_noise_filter.hpp"
#include <gtest/gtest.h>

namespace
{
using namespace aruco_precision_landing_cpp;
using namespace singer_process_noise_offline;

TEST(SingerProcessNoise, FrozenAmplitudeMatchesSelectedModel)
{
  for (double dt : {0.0, .005, .05, .25, 1.0}) {
    const auto a = matrices(dt, .02); const auto b = singer_translation::matrices(dt, .25);
    EXPECT_DOUBLE_EQ((a.f - b.f).cwiseAbs().maxCoeff(), 0.0);
    EXPECT_DOUBLE_EQ((a.q - b.q).cwiseAbs().maxCoeff(), 0.0);
  }
}

TEST(SingerProcessNoise, RegisteredBaselineExactlyMatchesFrozenFilterHistory)
{
  Filter candidate(.02); singer_translation::Filter frozen(.25);
  const std::array<Eigen::Vector3d, 4> observations{
    Eigen::Vector3d(1.0, -2.0, .5), Eigen::Vector3d(1.02, -1.99, .48),
    Eigen::Vector3d(1.05, -1.96, .45), Eigen::Vector3d(1.2, -1.8, .3)};
  const std::array<int, 4> statuses{0, 1, 1, 2};
  for (std::size_t i = 0; i < observations.size(); ++i) {
    const double now = 1000.0 + static_cast<double>(i) * .05;
    candidate.observe(observations[i], statuses[i], now);
    frozen.observe(observations[i], statuses[i], now);
    for (int axis = 0; axis < 3; ++axis) {
      EXPECT_DOUBLE_EQ((candidate.state()[axis] - frozen.state()[axis]).norm(), 0.0);
      EXPECT_DOUBLE_EQ((candidate.covariance()[axis] - frozen.covariance()[axis]).norm(), 0.0);
    }
    for (double tau : {.05, 1.0}) {
      EXPECT_DOUBLE_EQ((candidate.predict(now + tau) - frozen.predict(now + tau)).norm(), 0.0);
    }
  }
}

TEST(SingerProcessNoise, CovarianceScalesWithAmplitudeSquared)
{
  const auto low = matrices(.05, .01); const auto high = matrices(.05, .02);
  EXPECT_DOUBLE_EQ((high.f - low.f).norm(), 0.0);
  EXPECT_LE((high.q - 4.0 * low.q).cwiseAbs().maxCoeff(), 1e-15);
}

TEST(SingerProcessNoise, InvalidCandidateAndIntervalReject)
{
  EXPECT_THROW(matrices(.05, .03), std::invalid_argument);
  EXPECT_THROW(matrices(-1e-6, .02), std::invalid_argument);
  EXPECT_THROW(matrices(2.01, .02), std::invalid_argument);
  EXPECT_THROW(Filter(.03), std::invalid_argument);
}

TEST(SingerProcessNoise, ReinitializationAndMissingObservationPreserveContract)
{
  Filter f(.02); f.observe({1.0, -2.0, .5}, 0, 1000.0);
  const auto initial = f.predict(1000.0);
  EXPECT_DOUBLE_EQ(initial(0, 0), 1.0); EXPECT_DOUBLE_EQ(initial(1, 0), -2.0); EXPECT_DOUBLE_EQ(initial(2, 0), .5);
  const auto before = f.state(); f.observe({99.0, 99.0, 99.0}, 3, 1000.05);
  EXPECT_EQ(f.anchor(), 1000.0);
  for (int axis = 0; axis < 3; ++axis) {EXPECT_EQ((f.state()[axis] - before[axis]).norm(), 0.0);}
  f.observe({2.0, -1.0, .4}, 2, 1000.05);
  const auto reset = f.predict(1000.05);
  EXPECT_DOUBLE_EQ(reset(0, 0), 2.0); EXPECT_DOUBLE_EQ(reset(1, 0), -1.0); EXPECT_DOUBLE_EQ(reset(2, 0), .4);
}
}  // namespace
