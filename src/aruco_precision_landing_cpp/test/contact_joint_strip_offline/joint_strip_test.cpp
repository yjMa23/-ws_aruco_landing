// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "joint_strip.hpp"
#include <cmath>
#include <limits>
#include <gtest/gtest.h>

namespace s=aruco_precision_landing_cpp::joint_strip_offline;
namespace c=aruco_precision_landing_cpp::causal_harmonic_offline;
namespace
{
c::Observation observation(double t,double frequency=.7)
{
  c::Observation o;o.time_s=1000.+t;o.body_position={.1*t*t,.3*std::sin(.5*t),-5.+.1*std::cos(.2*t)};
  const Eigen::Vector3d p(.2+.02*t,-.2+.01*t,.015*std::sin(frequency*t)+.01*t);
  o.relative_position=p-o.body_position;
  o.deck_rotation=Eigen::Quaterniond(Eigen::AngleAxisd(0x1.921fb54442d18p+1,Eigen::Vector3d::UnitX())*
    Eigen::AngleAxisd(.4+.05*t,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(.02*std::sin(.5*t),Eigen::Vector3d::UnitX())*
    Eigen::AngleAxisd(-.01*std::cos(.4*t),Eigen::Vector3d::UnitY()));return o;
}
Eigen::Vector3d velocity(double t) {return {.2*t,.15*std::cos(.5*t),-.02*std::sin(.2*t)};}
c::Anchor anchor(double t)
{
  c::Anchor a;a.time_s=1000.+t;a.position=observation(t).body_position;a.velocity=velocity(t);
  a.rotation=Eigen::Quaterniond(Eigen::AngleAxisd(.25,Eigen::Vector3d(1.,2.,-1.).normalized()));a.omega={.04,-.03,.02};return a;
}
s::Snapshot populated(double frequency=.7)
{
  s::Estimator estimator;
  for (int k=0;k<=120;++k) {const auto o=observation(k*.05,frequency);const auto r=estimator.update(o,velocity(k*.05),o.time_s);EXPECT_EQ(r.status,s::Status::kAccepted);}
  const auto snapshot=estimator.snapshot(1006.);EXPECT_TRUE(snapshot);return *snapshot;
}
}
TEST(JointStrip, IntervalTrigCoversQuadrantsAndLongArgument)
{
  for (int i=-930;i<=930;++i) {
    const double x=i*.1;const auto sc=s::sine_cosine(s::Interval(x));
    EXPECT_LE(sc[0].lo,std::sin(x));EXPECT_GE(sc[0].hi,std::sin(x));EXPECT_LE(sc[1].lo,std::cos(x));EXPECT_GE(sc[1].hi,std::cos(x));
  }
}
TEST(JointStrip, LiftedRemainderContainsFrequencyEndpoints)
{
  const double w=.1+(3.-.1)/256.,radius=(3.-.1)/256.;
  for (double actual:{.1,.1+2*radius}) {for (double t:{0.,5.,15.,31.}) {for (int d=0;d<3;++d) {
    const auto row=s::basis(s::Interval(t),w,d,true);const double cc=.3,dd=-.2;
    const std::array<double,6> x{.1,.01,cc,dd,cc*(actual-w),dd*(actual-w)};s::Interval lifted;
    for (int i=0;i<6;++i) {lifted=lifted+row[i]*s::Interval(x[i]);}
    const double value=d==0?.1+.01*t+cc*std::sin(actual*t)+dd*(std::cos(actual*t)-1.):d==1?.01+actual*cc*std::cos(actual*t)-actual*dd*std::sin(actual*t):-actual*actual*(cc*std::sin(actual*t)+dd*std::cos(actual*t));
    const double error=s::remainder(s::Interval(t),s::up(radius),std::hypot(cc,dd),d);
    EXPECT_LE(lifted.lo-error,value+1e-13);EXPECT_GE(lifted.hi+error,value-1e-13);
  }}}
}
TEST(JointStrip, GeneralYawLowAndHighFrequencyTruthInsideNativeBounds)
{
  for (double frequency:{.1,3.}) {
    const auto snapshot=populated(frequency);const auto points=s::Estimator::predict(snapshot,{0.,.05,.25,1.},anchor(6.));ASSERT_TRUE(points);
    for (const auto & p:*points) {
      const double t=6.+p.tau;const auto future=observation(t,frequency);const auto absolute=future.relative_position+future.body_position;
      const auto y=absolute-snapshot.first_body-(t)*snapshot.first_velocity;
      for (int i=0;i<3;++i) {EXPECT_LE(p.bounds[i][0].lo,y[i]+1e-12);EXPECT_GE(p.bounds[i][0].hi,y[i]-1e-12);}
      const std::array<double,3> angles{.4+.05*t,.02*std::sin(.5*t),-.01*std::cos(.4*t)};
      for (int i=0;i<3;++i) {EXPECT_LE(p.bounds[i+3][0].lo,angles[i]+1e-12);EXPECT_GE(p.bounds[i+3][0].hi,angles[i]-1e-12);}
      EXPECT_TRUE(p.relative_mean.position.allFinite());EXPECT_TRUE(std::isfinite(p.ideal_gap_budget));
    }
  }
}
TEST(JointStrip, LongYawAmbiguityKeepsOtherChannelHistory)
{
  s::Estimator estimator;
  for (int k=0;k<40;++k) {const auto o=observation(.05*k);estimator.update(o,velocity(.05*k),o.time_s);}
  auto o=observation(4.);const auto report=estimator.update(o,velocity(4.),o.time_s);
  ASSERT_EQ(report.status,s::Status::kYawRecaptured);EXPECT_EQ(report.samples[0],41U);EXPECT_EQ(report.samples[4],41U);EXPECT_EQ(report.samples[3],1U);EXPECT_FALSE(estimator.snapshot(1004.));
  for (int k=1;k<20;++k) {o=observation(4.+.05*k);estimator.update(o,velocity(4.+.05*k),o.time_s);}
  const auto ready=estimator.snapshot(1004.95);ASSERT_TRUE(ready);EXPECT_EQ(ready->axes[0].times.size(),60U);EXPECT_EQ(ready->axes[3].times.size(),20U);EXPECT_EQ(ready->generation,1U);
}
TEST(JointStrip, NonmonotonicInvalidAndStaleDoNotRefreshHistory)
{
  s::Estimator estimator;const auto o=observation(0.);estimator.update(o,velocity(0.),o.time_s);
  EXPECT_EQ(estimator.update(o,velocity(0.),o.time_s).status,s::Status::kNonmonotonic);
  auto bad=observation(.05);bad.deck_rotation.coeffs().setZero();EXPECT_EQ(estimator.update(bad,velocity(.05),bad.time_s).status,s::Status::kInvalid);
  for (int k=1;k<20;++k) {const auto next=observation(k*.05);estimator.update(next,velocity(k*.05),next.time_s);}
  const auto ready=estimator.snapshot(1000.95);ASSERT_TRUE(ready);EXPECT_EQ(ready->axes[0].times.size(),20U);EXPECT_FALSE(estimator.snapshot(1002.));EXPECT_FALSE(estimator.snapshot(1000.9));
}
TEST(JointStrip, SharedAffineOdometryBiasCancelsInputAndRelativeMean)
{
  s::Estimator a,b;const Eigen::Vector3d offset(20.,-10.,3.),drift(.005,-.003,.002);
  for (int k=0;k<=80;++k) {
    auto o=observation(.05*k);a.update(o,velocity(.05*k),o.time_s);o.body_position+=offset+drift*o.time_s;b.update(o,velocity(.05*k)+drift,o.time_s);
  }
  const auto x=a.snapshot(1004.),y=b.snapshot(1004.);ASSERT_TRUE(x);ASSERT_TRUE(y);
  for (int axis=0;axis<3;++axis) {for (std::size_t k=0;k<x->axes[axis].values.size();++k) {EXPECT_NEAR(x->axes[axis].values[k],y->axes[axis].values[k],2e-13);}}
  auto first=anchor(4.),second=first;second.position+=offset+drift*first.time_s;second.velocity+=drift;
  const auto p=s::Estimator::predict(*x,{.05},first),q=s::Estimator::predict(*y,{.05},second);ASSERT_TRUE(p);ASSERT_TRUE(q);
  EXPECT_LT((p->front().relative_mean.position-q->front().relative_mean.position).norm(),1e-5);
}
TEST(JointStrip, FutureObservationsLeaveIssuedSnapshotImmutable)
{
  s::Estimator e;for (int k=0;k<40;++k) {const auto o=observation(k*.05);e.update(o,velocity(k*.05),o.time_s);}
  const auto old=e.snapshot(1001.95);ASSERT_TRUE(old);const auto before=s::Estimator::predict(*old,{.05},anchor(1.95));ASSERT_TRUE(before);
  auto o=observation(2.);o.relative_position.array()+=100.;e.update(o,velocity(2.),o.time_s);
  const auto after=s::Estimator::predict(*old,{.05},anchor(1.95));ASSERT_TRUE(after);
  EXPECT_EQ(before->front().ideal_gap_budget,after->front().ideal_gap_budget);EXPECT_EQ(before->front().relative_mean.position,after->front().relative_mean.position);
}
TEST(JointStrip, JointDerivativeSupportRetainsSameParameterCorrelation)
{
  const auto snapshot=populated();const auto & axis=snapshot.axes[2];
  const auto joint=s::Estimator::joint_support(axis,1006.,.05,{1.,.2,0.});const auto p=s::Estimator::joint_support(axis,1006.,.05,{1.,0.,0.}),v=s::Estimator::joint_support(axis,1006.,.05,{0.,1.,0.});
  ASSERT_TRUE(joint);ASSERT_TRUE(p);ASSERT_TRUE(v);EXPECT_LE(joint->hi-joint->lo,(p->hi-p->lo)+.2*(v->hi-v->lo)+1e-8);
}
TEST(JointStrip, BatchSupportMatchesSingleExactlyAndRejectsAnyBadDirection)
{
  const auto state=s::ellipsoid::from_box(s::ellipsoid::Vector::Zero(),s::ellipsoid::Vector::Ones());ASSERT_TRUE(state);
  std::vector<s::ellipsoid::Vector> directions{s::ellipsoid::Vector::Ones(),s::ellipsoid::Vector::Unit(0),s::ellipsoid::Vector::Zero()};
  const auto batch=s::ellipsoid::support_batch(*state,directions);ASSERT_TRUE(batch);
  for (std::size_t i=0;i<directions.size();++i) {const auto single=s::ellipsoid::support(*state,directions[i]);ASSERT_TRUE(single);EXPECT_EQ(single->lower,(*batch)[i].lower);EXPECT_EQ(single->upper,(*batch)[i].upper);}
  directions.back()[0]=std::numeric_limits<double>::quiet_NaN();EXPECT_FALSE(s::ellipsoid::support_batch(*state,directions));
}
TEST(JointStrip, RelativeMeanDerivativesWithRotatingReference)
{
  const auto snapshot=populated();const double h=1e-5;const auto p=s::Estimator::predict(snapshot,{.4-h,.4,.4+h},anchor(6.));ASSERT_TRUE(p);
  const auto & lo=(*p)[0].relative_mean;const auto & mid=(*p)[1].relative_mean;const auto & hi=(*p)[2].relative_mean;
  EXPECT_LT(((hi.position-lo.position)/(2*h)-mid.velocity).norm(),1e-6);
  const Eigen::AngleAxisd angle(hi.rotation*lo.rotation.conjugate());const Eigen::Vector3d omega=angle.axis()*angle.angle()/(2*h);
  EXPECT_LT((omega-mid.omega).norm(),1e-6);EXPECT_LT(((hi.omega-lo.omega)/(2*h)-mid.alpha).norm(),1e-6);
}
TEST(JointStrip, NonalignedReceiveTimeCannotLeakIntoEarlierSnapshot)
{
  s::Estimator estimator;
  for (int k=0;k<20;++k) {const auto o=observation(k*.05);estimator.update(o,velocity(k*.05),o.time_s+.073);}
  EXPECT_FALSE(estimator.snapshot(1001.013));EXPECT_TRUE(estimator.snapshot(1001.023));
  const auto next=observation(1.);EXPECT_EQ(estimator.update(next,velocity(1.),1001.01).status,s::Status::kNonmonotonic);
}
TEST(JointStrip, ObservedModelDomainViolationInvalidatesFreshSnapshot)
{
  s::Estimator estimator;for (int k=0;k<20;++k) {const auto o=observation(k*.05);estimator.update(o,velocity(k*.05),o.time_s);}
  ASSERT_TRUE(estimator.snapshot(1000.95));auto o=observation(1.);
  o.deck_rotation=Eigen::Quaterniond(Eigen::AngleAxisd(0x1.921fb54442d18p+1,Eigen::Vector3d::UnitX())*Eigen::AngleAxisd(.5,Eigen::Vector3d::UnitX()));
  EXPECT_EQ(estimator.update(o,velocity(1.),o.time_s).status,s::Status::kOutside);EXPECT_FALSE(estimator.snapshot(1001.));
}
