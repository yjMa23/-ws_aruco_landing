// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "coarse_recovery.hpp"
using namespace aruco_precision_landing_cpp;
TEST(ObservedCoarseRecoveryAbort, FreshGnssCannotGenerateTargetsAfterAbort)
{
  std::vector<observed_coarse::Sample> rows;
  for (int j=0;j<7;++j) {rows.push_back({1000.+j*.2,1000.1+j*.2,coarse_config::reference(),Eigen::Vector3d::Zero()});}
  for (int j=0;j<7;++j) {rows.push_back({1003.2+j*.2,1003.3+j*.2,coarse_config::reference(),Eigen::Vector3d::Zero()});}
  observed_coarse::Recovery recovery(rows);
  for (int j=0;j<7;++j) {recovery.consume(1000.1+j*.2);}
  NativeExecutionState body;body.position_ned_m.z()=-1.;recovery.enter(body);
  observed_common::Frame frame;frame.origin_time=rows[6].release_s;
  EXPECT_FALSE(recovery.visual_allowed(frame,body,true,false));ASSERT_FALSE(recovery.aborted());
  ASSERT_TRUE(recovery.target(frame,Eigen::Vector2d::Zero()));
  frame.origin_time=1002.5;recovery.consume(frame.origin_time);
  EXPECT_FALSE(recovery.visual_allowed(frame,body,true,false));ASSERT_TRUE(recovery.aborted());
  for (int j=0;j<7;++j) {recovery.consume(1003.3+j*.2);}
  frame.origin_time=rows.back().release_s;ASSERT_TRUE(recovery.estimate(frame.origin_time));
  EXPECT_FALSE(recovery.visual_allowed(frame,body,true,false));EXPECT_TRUE(recovery.aborted());
  EXPECT_FALSE(recovery.target(frame,Eigen::Vector2d::Zero()));
}
