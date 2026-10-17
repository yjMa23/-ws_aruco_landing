// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "singer_translation.hpp"
namespace st=aruco_precision_landing_cpp::singer_translation;
using Eigen::Vector3d;using Eigen::Matrix3d;
TEST(Singer, AnalyticTransitionAndCaPolynomialNoise)
{
 for(double time:st::kTimes){for(double dt:{0.,.001,.05,.31,1.,2.}){const auto m=st::matrices(dt,time);Matrix3d f=Matrix3d::Identity();f(0,1)=dt;if(time==0.){f(0,2)=.5*dt*dt;f(1,2)=dt;Matrix3d q;q<<std::pow(dt,5)/20,std::pow(dt,4)/8,std::pow(dt,3)/6,std::pow(dt,4)/8,std::pow(dt,3)/3,dt*dt/2,std::pow(dt,3)/6,dt*dt/2,dt;EXPECT_LE((m.q-.0004*q).norm(),2e-13);}else{double decay=std::exp(-dt/time);f(0,2)=time*dt-time*time*(1.-decay);f(1,2)=time*(1.-decay);f(2,2)=decay;}EXPECT_LE((m.f-f).norm(),2e-12);}}
}
TEST(Singer, SemigroupAndPositiveCovariance)
{
 for(double time:st::kTimes){auto a=st::matrices(.27,time),b=st::matrices(.6,time),c=st::matrices(.87,time);EXPECT_LE((c.f-b.f*a.f).norm(),2e-12);EXPECT_LE((c.q-b.f*a.q*b.f.transpose()-b.q).norm(),2e-13);EXPECT_GE(Eigen::SelfAdjointEigenSolver<Matrix3d>(c.q).eigenvalues().minCoeff(),0.);if(time>0.){EXPECT_NEAR(c.q(2,2),.0004*time/2*(1-std::exp(-2*.87/time)),2e-13);}}
}
TEST(Singer, InvalidInputsAndAtomicFailure)
{
 for(double dt:{-.1,2.1,double(NAN),double(INFINITY)}){EXPECT_THROW(st::matrices(dt,1.),std::invalid_argument);}
 EXPECT_THROW(st::matrices(.1,-1.),std::invalid_argument);
 EXPECT_THROW(st::Filter(.3),std::invalid_argument);
 st::Filter f(1.);EXPECT_THROW(f.predict(1.),std::runtime_error);
 EXPECT_THROW(f.observe(Vector3d::Zero(),1,1.),std::runtime_error);
 f.observe(Vector3d::Ones(),0,1.);auto x=f.state();auto p=f.covariance();EXPECT_THROW(f.observe(Vector3d(NAN,0,0),1,1.05),std::invalid_argument);
 EXPECT_THROW(f.observe(Vector3d::Zero(),1,1.),std::runtime_error);
 EXPECT_THROW(f.observe(Vector3d::Zero(),1,4.),std::invalid_argument);
 EXPECT_EQ(x,f.state());EXPECT_EQ(p,f.covariance());
}
TEST(Singer, MissingRejectedAndPredictionAreCausalAndReinitClears)
{
 st::Filter a(.5),b(.5);a.observe(Vector3d::Ones(),0,1.);b.observe(Vector3d::Ones(),0,1.);
 for(int i=1;i<30;++i){double now=1.+i*.05;Vector3d z(now*now,-now,.3);a.observe(z,1,now);b.observe(z,1,now);}auto x=a.state();auto p=a.covariance();a.observe(Vector3d(NAN,INFINITY,0),-1,NAN);a.observe(Vector3d::Constant(1e9),3,99.);EXPECT_EQ(x,a.state());EXPECT_EQ(p,a.covariance());auto forecast=a.predict(a.anchor()+1.);EXPECT_TRUE(forecast.allFinite());EXPECT_EQ(x,a.state());a.observe(Vector3d(1,2,3),1,2.6);b.observe(Vector3d(1,2,3),1,2.6);EXPECT_EQ(a.state(),b.state());a.observe(Vector3d::Zero(),2,2.65);st::Filter fresh(.5);fresh.observe(Vector3d::Zero(),0,2.65);EXPECT_EQ(a.state(),fresh.state());EXPECT_EQ(a.covariance(),fresh.covariance());
}
TEST(Singer, IrregularObservationsJosephPsdAndGlobalTranslation)
{
 st::Filter a(2.),b(2.);Vector3d delta(80.,-23.,5.);for(int i=0;i<100;++i){double t=1.+.03*i+.003*std::sin(i);Vector3d z(.2*t,-.1*t,.02*std::sin(t));a.observe(z,i?1:0,t);b.observe(z+delta,i?1:0,t);for(const auto & p:a.covariance()){EXPECT_LE((p-p.transpose()).norm(),1e-14);EXPECT_GE(Eigen::SelfAdjointEigenSolver<Matrix3d>(p).eigenvalues().minCoeff(),0.);}}
 Matrix3d difference=b.predict(5.)-a.predict(5.);EXPECT_LE((difference.col(0)-delta).norm(),2e-11);EXPECT_LE(difference.rightCols<2>().norm(),2e-11);
}
TEST(Singer, CaLimit)
{
 auto a=st::matrices(.2,0.),b=st::matrices(.2,1e9);EXPECT_LE((a.f-b.f).norm(),3e-10);EXPECT_LE((a.q-b.q).norm(),3e-13);
}
TEST(Singer, OriginalClockFailurePrecedesNewHistory)
{
 using namespace aruco_precision_landing_cpp;const auto * path=std::getenv("CONTACT_OBSERVED_EXPORT"),*proof=std::getenv("CONTACT_OBSERVED_PROOF");ASSERT_TRUE(path&&proof);observed_common::Source source(path,proof);auto rows=source.episode(0);st::Stream s(source,0,.5);for(int i=0;i<8;++i){s.next(rows[i]);}auto x=s.filter().state();auto p=s.filter().covariance();auto bad=rows[8];++bad.epoch;EXPECT_THROW(s.next(bad),std::runtime_error);
 EXPECT_EQ(x,s.filter().state());EXPECT_EQ(p,s.filter().covariance());EXPECT_NO_THROW(s.next(rows[8]));
 EXPECT_THROW(s.next(rows[8]),std::runtime_error);
}
