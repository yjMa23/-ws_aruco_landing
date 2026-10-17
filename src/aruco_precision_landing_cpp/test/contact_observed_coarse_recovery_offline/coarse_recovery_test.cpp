// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "coarse_recovery.hpp"
using namespace aruco_precision_landing_cpp;
namespace
{
std::vector<observed_coarse::Sample> samples()
{
  std::vector<observed_coarse::Sample> out;
  for (int j=0;j<10;++j) {out.push_back({1000.+j*.2,1000.1+j*.2,coarse_config::reference(),Eigen::Vector3d::Zero()});}
  return out;
}
}
TEST(ObservedCoarseRecovery, FutureRowsDoNotChangeConsumedPrefixAndExpiredGnssAborts)
{
  auto rows=samples(),changed=rows;changed.back().fix.altitude_m=100.;
  observed_coarse::Recovery a(rows),b(changed);
  a.consume(1000.09);EXPECT_FALSE(a.estimate(1000.09));
  for (int j=0;j<=6;++j) {a.consume(1000.1+j*.2);b.consume(1000.1+j*.2);}
  ASSERT_TRUE(a.estimate(1001.31));
  NativeExecutionState body;body.position_ned_m.z()=-1.;a.enter(body);b.enter(body);
  observed_common::Frame f;f.origin_time=1001.31;
  EXPECT_FALSE(a.visual_allowed(f,body,true,false));EXPECT_FALSE(b.visual_allowed(f,body,true,false));
  auto target=a.target(f,Eigen::Vector2d::Zero());ASSERT_TRUE(target);EXPECT_NEAR(target->position[2],-1.015,1e-6);
  std::ostringstream left,right;a.log(left,26,1001.31);b.target(f,Eigen::Vector2d::Zero());b.log(right,26,1001.31);EXPECT_EQ(left.str(),right.str());
  f.origin_time=1003.;a.consume(f.origin_time);EXPECT_FALSE(a.visual_allowed(f,body,true,false));EXPECT_TRUE(a.aborted());EXPECT_FALSE(a.target(f,Eigen::Vector2d::Zero()));
  EXPECT_THROW(b.consume(1000.),std::runtime_error);
}
TEST(ObservedCoarseRecovery, MalformedAndReorderedMeasurementsAreRejected)
{
  auto invalid=samples();invalid[1].release_s=999.;
  EXPECT_THROW(observed_coarse::Recovery bad(invalid),std::runtime_error);
  invalid=samples();invalid[1].velocity_enu.x()=NAN;
  EXPECT_THROW(observed_coarse::Recovery bad(invalid),std::runtime_error);
  const auto path="coarse_invalid_measurements.csv";
  {std::ofstream out(path);out << "scene,sample_s,release_s,latitude_deg,longitude_deg,altitude_m,ve,vn,vu\n0,1000,999,47,8,0,0,0,0\n";}
  EXPECT_THROW(observed_coarse::read_samples(path,0),std::runtime_error);
  {std::ofstream out(path);out << "scene,sample_s,release_s,latitude_deg,longitude_deg,altitude_m,ve,vn,vu\n0,1000,1000.1,47,8,0,0,0,0\n0,1000,1000.2,47,8,0,0,0,0\n";}
  EXPECT_THROW(observed_coarse::read_samples(path,0),std::runtime_error);
  {std::ofstream out(path);out << "scene,sample_s,release_s,latitude_deg,longitude_deg,altitude_m,ve,vn,vu\n0,1000,1000.1,nan,8,0,0,0,0\n";}
  EXPECT_THROW(observed_coarse::read_samples(path,0),std::runtime_error);
  std::filesystem::remove(path);
}

TEST(ObservedCoarseRecovery, LateBatchDoesNotBackdateGnssStableHistory)
{
  observed_coarse::Recovery recovery(samples());recovery.consume(1001.31);
  NativeExecutionState body;body.position_ned_m.z()=-1.;recovery.enter(body);
  observed_common::Frame frame;frame.origin_time=1001.31;
  EXPECT_FALSE(recovery.visual_allowed(frame,body,true,false));EXPECT_TRUE(recovery.aborted());
  EXPECT_FALSE(recovery.target(frame,Eigen::Vector2d::Zero()));
}
