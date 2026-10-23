// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "strip_ellipsoid.hpp"
#include <cfenv>
#include <cmath>
#include <limits>
#include <gtest/gtest.h>
#include <Eigen/Cholesky>
#include <Eigen/LU>

namespace s=aruco_precision_landing_cpp::strip_ellipsoid_offline;
namespace
{
s::State box() {return *s::from_box(s::Vector::Zero(),s::Vector::Ones());}
bool same(const s::State & a,const s::State & b)
{return (a.center.array()==b.center.array()).all() && (a.shape.array()==b.shape.array()).all();}
}
TEST(StripEllipsoid, BoxContainsAllCorners)
{
  const s::Vector width=(s::Vector()<<.1,.2,.3,.4,.5,.6).finished();
  const auto state=s::from_box(s::Vector::Constant(2.),width);ASSERT_TRUE(state);
  for (int bits=0;bits<64;++bits) {
    s::Vector delta;for (int j=0;j<6;++j) {delta[j]=((bits>>j)&1?1.:-1.)*width[j];}
    EXPECT_LE(delta.dot(state->shape.ldlt().solve(delta)),1.);
  }
}
TEST(StripEllipsoid, CentralStripContractsAndPreservesSection)
{
  const auto old=box();s::Vector a=s::Vector::Unit(0);const auto r=s::update(old,a,0.,.2);
  ASSERT_EQ(r.status,s::Status::kUpdated);EXPECT_LT(r.state.shape.determinant(),old.shape.determinant());
  for (int i=0;i<6;++i) {
    s::Vector x=s::Vector::Zero();x[i]=i==0?.2:std::sqrt(6.);
    EXPECT_LE((x-r.state.center).dot(r.state.shape.ldlt().solve(x-r.state.center)),1.+1e-12);
  }
}
TEST(StripEllipsoid, CorrelatedOffCenterCutContainsBoundaryPoints)
{
  auto old=box();s::Matrix t=s::Matrix::Identity();t(1,0)=.25;t(2,1)=-.125;old.shape=t*old.shape*t.transpose();
  const s::Vector a=s::Vector::Unit(0);const auto r=s::update(old,a,.5,.1);ASSERT_EQ(r.status,s::Status::kUpdated);
  for (int j=0;j<180;++j) {
    s::Vector u=s::Vector::Zero();u[0]=.4+.2*(j%2);u[1]=std::sqrt(6.-u[0]*u[0])*std::cos(j);u[2]=std::sqrt(6.-u[0]*u[0])*std::sin(j);
    const s::Vector point=t*u;EXPECT_LE((point-r.state.center).dot(r.state.shape.ldlt().solve(point-r.state.center)),1.+1e-11);
  }
}
TEST(StripEllipsoid, StrictInconsistentStripIsEmpty)
{
  const auto old=box();const auto r=s::update(old,s::Vector::Unit(0),5.,.1);
  EXPECT_EQ(r.status,s::Status::kEmpty);EXPECT_LT(r.k_upper,0.);EXPECT_TRUE(same(r.state,old));
}
TEST(StripEllipsoid, ConstantStripHasExactDecision)
{
  const auto old=box();EXPECT_EQ(s::update(old,s::Vector::Zero(),.1,.1).status,s::Status::kUnchanged);
  EXPECT_EQ(s::update(old,s::Vector::Zero(),.2,.1).status,s::Status::kEmpty);
}
TEST(StripEllipsoid, UninformativeStripLeavesExactState)
{
  const auto old=box();const auto r=s::update(old,s::Vector::Unit(0),0.,10.);
  EXPECT_EQ(r.status,s::Status::kUnchanged);EXPECT_TRUE(same(r.state,old));
}
TEST(StripEllipsoid, UnrepresentableBetaKeepsOriginalSet)
{
  const auto old=box();const auto r=s::update(old,s::Vector::Unit(0),0.,1e-160);
  EXPECT_EQ(r.status,s::Status::kFallback);EXPECT_TRUE(same(r.state,old));
}
TEST(StripEllipsoid, InvalidShapeOrNoiseNeverUpdates)
{
  auto old=box();EXPECT_EQ(s::update(old,s::Vector::Unit(0),0.,0.).status,s::Status::kInvalid);
  old.shape(0,1)=.01;EXPECT_EQ(s::update(old,s::Vector::Unit(0),0.,.1).status,s::Status::kInvalid);
  old=box();old.shape(0,0)=-1.;EXPECT_EQ(s::update(old,s::Vector::Unit(0),0.,.1).status,s::Status::kInvalid);
}
TEST(StripEllipsoid, SupportContainsExactBoxEllipsoidExtrema)
{
  const auto old=box();const s::Vector a=s::Vector::Ones();const auto r=s::support(old,a);ASSERT_TRUE(r);
  EXPECT_LE(r->lower,-6.);EXPECT_GE(r->upper,6.);
}
TEST(StripEllipsoid, ContinuousConsistentStripsRetainFeasiblePoint)
{
  auto current=box();const s::Vector x=s::Vector::Constant(.1);
  for (int j=0;j<100;++j) {
    s::Vector a;for (int k=0;k<6;++k) {a[k]=std::sin(.17*j+k);}
    const auto r=s::update(current,a,a.dot(x)+.01*std::cos(j),.03);
    ASSERT_NE(r.status,s::Status::kEmpty);ASSERT_NE(r.status,s::Status::kInvalid);current=r.state;
    EXPECT_LE((x-current.center).dot(current.shape.ldlt().solve(x-current.center)),1.+1e-10);
  }
}
TEST(StripEllipsoid, WrongRoundingModeAndDegenerateBoxReject)
{
  ASSERT_TRUE(s::arithmetic_mode_valid());const auto old=box();
  std::fesetround(FE_DOWNWARD);const auto r=s::update(old,s::Vector::Unit(0),0.,.1);std::fesetround(FE_TONEAREST);
  EXPECT_EQ(r.status,s::Status::kInvalid);EXPECT_TRUE(same(r.state,old));
  EXPECT_FALSE(s::from_box(s::Vector::Zero(),s::Vector::Zero()));
  s::Vector bad=s::Vector::Ones();bad[0]=std::numeric_limits<double>::quiet_NaN();EXPECT_FALSE(s::from_box(bad,s::Vector::Ones()));
}
