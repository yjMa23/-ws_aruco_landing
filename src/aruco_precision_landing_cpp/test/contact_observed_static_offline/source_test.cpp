// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_global_position_publication_offline/test_input.hpp"
#include <gtest/gtest.h>
#ifndef OBSERVED_STATIC_IDENTITY_ONLY
#include "sensor_source.hpp"
#include <limits>
#endif

namespace g=aruco_precision_landing_cpp::global_position_publication_offline;
namespace p=aruco_precision_landing_cpp::physical_interpolation_offline;

TEST(ObservedStaticIdentity,ExplicitCurrentCountDoesNotPretendToBeOriginal171)
{
  auto input=test_input::source(false,1);auto & axis=input["axes"][0];
  axis["expected_samples"]=93;axis["models"][0]["samples"]=93;
  EXPECT_NO_THROW(p::prepare(axis,input["reference_axes"][0],1009.65,0.,.16));
#ifndef OBSERVED_STATIC_IDENTITY_ONLY
  const auto core=g::Clock::now();auto owner=g::prepare(input,test_input::owner(0,0,1),0,core,test_input::deadline());
  ASSERT_TRUE(owner.ready)<<owner.journal;
  const auto result=g::transact(input,0,{&owner},core,test_input::deadline());
  EXPECT_TRUE(result.complete)<<result.journal;
#endif
}

TEST(ObservedStaticIdentity,DefaultAndMismatchedCountsFailClosed)
{
  auto input=test_input::source(false,1);auto & axis=input["axes"][0];axis["models"][0]["samples"]=93;
  EXPECT_THROW(p::prepare(axis,input["reference_axes"][0],1009.65,0.,.16),std::exception);
  axis["expected_samples"]=94;
  EXPECT_THROW(p::prepare(axis,input["reference_axes"][0],1009.65,0.,.16),std::exception);
#ifndef OBSERVED_STATIC_IDENTITY_ONLY
  axis["expected_samples"]=93;const auto core=g::Clock::now();
  auto owner=g::prepare(input,test_input::owner(0,0,1),0,core,test_input::deadline());ASSERT_TRUE(owner.ready);
  axis["expected_samples"]=94;axis["models"][0]["samples"]=94;
  EXPECT_FALSE(g::transact(input,0,{&owner},core,test_input::deadline()).complete);
  EXPECT_EQ(owner.upper_calls,0);
#endif
}

#ifndef OBSERVED_STATIC_IDENTITY_ONLY
namespace s=aruco_precision_landing_cpp::observed_static_offline;
TEST(ObservedStaticCoordinates,NonzeroRoundingResidualEnlargesTheWholeCellEnclosure)
{
  namespace n=aruco_precision_landing_cpp::native_continuous_offline;
  std::array<n::Cell,200> cells{};for(int k=0;k<200;++k) {cells[k].left=k/200.;cells[k].right=(k+1)/200.;}
  g::Mean strip{},world{};strip[0]={.1,.1,0.};world=strip;world[0]={.1+.2,.1+.2,0.};
  const auto original=g::old::snapshot(cells,strip,1000.);
  const g::Json anchor={{"time_s",1000.},{"body_position_ned",{.2,0.,0.}},{"body_velocity_ned",{.2,0.,0.}}};
  const auto output=s::to_world_publication(original,strip,world,anchor,1000.);
  // binary64(.1)+binary64(.2)-binary64(.1+.2)的精确残差是-2^-55。
  const double residual=-std::ldexp(1.,-55);const auto & rounding=output.at("coordinate_rounding");
  for(const char * key:{"delta_p","delta_v"}) {
    EXPECT_LT(rounding.at(key)[0][0].get<double>(),0.);
    EXPECT_LE(rounding.at(key)[0][0].get<double>(),residual);EXPECT_GE(rounding.at(key)[0][1].get<double>(),residual);
  }
  const auto & updated=output.at("world_publication").at("cells");ASSERT_EQ(updated.size(),200u);
  for(int k=0;k<200;++k) {
    const auto & error=updated[k].at("axis_error")[0];
    const long double a=static_cast<long double>(residual)*(1.L+cells[k].left),b=static_cast<long double>(residual)*(1.L+cells[k].right);
    EXPECT_LE(static_cast<long double>(error[0][0].get<double>()),b);
    EXPECT_GE(static_cast<long double>(error[0][1].get<double>()),a);
    EXPECT_LE(error[1][0].get<double>(),residual);EXPECT_GE(error[1][1].get<double>(),residual);
    EXPECT_EQ(error[2],original.at("cells")[k].at("axis_error")[0][2]);
    EXPECT_GE(updated[k].at("balls")[0].get<double>(),original.at("cells")[k].at("balls")[0].get<double>());
  }
  world[3][0]=.01;
  EXPECT_THROW(s::to_world_publication(original,strip,world,anchor,1000.),std::exception);
}

TEST(ObservedStaticSensor,OriginalDevelopmentGoldenSamplesIncludingLostImages)
{
  // 原generate-controller-development输出的固定行；运行测试不读取任何旧预测或support。
  const std::map<int,std::array<double,7>> golden{
    {0,{-0.0097567936897611958,0.0089274878846138262,4.991203252755958,0.0012857312715589856,0.99999786774457544,-0.0012727062615931302,0.00099580127117915415}},
    {119,{-1.1922671458002454,0.58965262361363568,4.9927858021812686,0.0018893838380335979,0.99999442895321045,0.001991717423989276,0.0018987767004043027}},
    {120,{-1.2153900705318434,0.59914895924360867,5.0201713633766154,-0.0025974555485034903,0.99999272861554866,0.0013509202824914224,-0.0024435537836604198}},
    {247,{-2.4642214873576913,1.2512847445531923,4.9776388097405269,-1.4629703991666816e-05,0.99999993065968729,0.00023337805287568293,-0.00028982973781952463}}};
  s::Sensor sensor;
  for(int tick=0;tick<=247;++tick) {
    const double t=tick*.05;const auto row=sensor.sample(tick,Eigen::Vector3d(.2*t,-.1*t,-5.),Eigen::Vector3d(.2,-.1,0.));
    if(!golden.count(tick)) {continue;}const auto & expected=golden.at(tick);
    for(int axis=0;axis<3;++axis) {EXPECT_DOUBLE_EQ(row["relative_position_ned"][axis].get<double>(),expected[axis]);}
    for(int component=0;component<4;++component) {EXPECT_DOUBLE_EQ(row["quaternion_wxyz"][component].get<double>(),expected[3+component]);}
    EXPECT_EQ(row["available"].get<bool>(),tick!=120);
  }
}

TEST(ObservedStaticIdentity,AdmissionFailureClosesWithoutReenteringRejectedGate)
{
  const auto input=test_input::source(false,1);const auto core=g::Clock::now();int calls=0;
  const auto owner=g::prepare(input,test_input::owner(0,0,1),0,core,test_input::deadline(),{},[&]{++calls;throw std::runtime_error("BLOCKED_STORAGE");});
  EXPECT_FALSE(owner.ready);EXPECT_EQ(calls,1);EXPECT_FALSE(owner.journal.empty());
}

TEST(ObservedStaticSensor,CurrentBodyMotionCancelsInOriginalFixedReference)
{
  s::Sensor fixed,moving;const Eigen::Vector3d anchor(.04,-.025,-5.),v(.2,-.1,0.);
  for(int tick=0;tick<=600;++tick) {
    const double t=.05*tick;const Eigen::Vector3d body=anchor+Eigen::Vector3d(.3*t*t,-.2*t*t,.1*t);
    const auto a=fixed.sample(tick,anchor,v),b=moving.sample(tick,body,tick?Eigen::Vector3d(.6*t,-.4*t,.1):v);
    EXPECT_EQ(a["available"],b["available"]);EXPECT_EQ(a["quaternion_wxyz"],b["quaternion_wxyz"]);
    if(!a["available"].get<bool>()) {continue;}
    for(int axis=0;axis<3;++axis) {
      EXPECT_NEAR(a["values"][axis].get<double>(),b["values"][axis].get<double>(),1e-12);
      const double n=a["relative_position_ned"][axis].get<double>()+anchor[axis];
      EXPECT_LE(std::abs(b["values"][axis].get<double>()+anchor[axis]+v[axis]*t),b["errors"][axis].get<double>());
      EXPECT_NEAR(b["relative_position_ned"][axis].get<double>()+body[axis],n,1e-12);
    }
  }
}

TEST(ObservedStaticSensor,OriginalDropoutAndYawReacquisitionArePreserved)
{
  s::Sensor sensor;int available=0,recaptures=0;
  for(int tick=0;tick<=600;++tick) {
    const auto row=sensor.sample(tick,Eigen::Vector3d(0.,0.,-5.),Eigen::Vector3d::Zero());
    const int loss=tick%300,phase=row["dropout_phase"];
    EXPECT_EQ(row["available"].get<bool>(),(tick+phase)%31>=2&&!(loss>=120&&loss<=128)&&!(loss>=200&&loss<=246));
    available+=row["available"].get<bool>();recaptures+=row["recapture"].get<bool>();
  }
  EXPECT_GT(available,400);EXPECT_EQ(recaptures,2);
  EXPECT_THROW(sensor.sample(601,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero()),std::invalid_argument);
}

TEST(ObservedStaticSensor,RejectedIdentityDoesNotConsumeNoiseOrHistory)
{
  s::Sensor sensor,fresh;const Eigen::Vector3d p(0.,0.,-5.),v=Eigen::Vector3d::Zero();
  EXPECT_THROW(sensor.sample(1,p,v),std::invalid_argument);
  Eigen::Vector3d invalid=p;invalid.x()=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(sensor.sample(0,invalid,v),std::invalid_argument);
  EXPECT_EQ(sensor.sample(0,p,v),fresh.sample(0,p,v));
  EXPECT_THROW(sensor.sample(0,p,v),std::invalid_argument);
  EXPECT_EQ(sensor.sample(1,p,v),fresh.sample(1,p,v));
}
#endif
