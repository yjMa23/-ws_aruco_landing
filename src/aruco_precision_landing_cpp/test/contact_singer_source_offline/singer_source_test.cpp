// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <fstream>
#include <iomanip>
#include "singer_source.hpp"
namespace ss=aruco_precision_landing_cpp::singer_source;namespace op=observed_prediction_offline;
namespace {
ss::Input sample(int tick){ss::Input x;x.episode="only_observation";x.seed=7;x.epoch=1;x.sequence=tick+1;x.tick=tick;x.origin=1000.+.05*tick;x.available=true;x.relative_pose.rotation=Eigen::Quaterniond(0.,1.,0.,0.);x.relative_pose.translation=Eigen::Vector3d(.01*tick,0.,5.);x.image_body_position=Eigen::Vector3d(0.,0.,-5.);return x;}
std::vector<op::Mean> curve(){op::Mean x;x.p<<1.,2.,3.;x.v<<.1,-.2,.03;x.a<<.01,.02,-.03;x.w<<.01,.02,.03;x.alpha<<.02,-.01,0.;std::vector<op::Mean> c{x};for(int i=1;i<=20;++i){x=ss::flow(x,.05);x.tau=i*.05;c.push_back(x);}return c;}
}
TEST(SingerSource, IdentityClockFailureDoesNotConsumeHistory)
{
 ss::Producer p("only_observation",7,1);p.next(sample(0));auto state=p.filter().state();auto bad=sample(1);bad.epoch=2;EXPECT_THROW(p.next(bad),std::runtime_error);
 EXPECT_EQ(state,p.filter().state());bad=sample(1);bad.sequence=3;EXPECT_THROW(p.next(bad),std::runtime_error);
 bad=sample(1);bad.origin+=.001;EXPECT_THROW(p.next(bad),std::runtime_error);
 EXPECT_NO_THROW(p.next(sample(1)));
 EXPECT_THROW(p.next(sample(1)),std::runtime_error);
}
TEST(SingerSource, MissingRejectedAndReinitializationRetainOriginalSemantics)
{
 ss::Producer p("only_observation",7,1);auto f=p.next(sample(0));EXPECT_EQ(f.status,0);EXPECT_EQ(f.accepted_count,1);for(int i=1;i<25;++i){f=p.next(sample(i));}EXPECT_TRUE(f.supported);auto state=p.filter().state();auto missing=sample(25);missing.available=false;f=p.next(missing);EXPECT_EQ(f.status,-1);EXPECT_EQ(state,p.filter().state());EXPECT_FALSE(f.supported);EXPECT_GT(f.age,0.);auto bad=sample(26);bad.relative_pose.rotation.coeffs().setZero();f=p.next(bad);EXPECT_GE(f.status,3);EXPECT_EQ(state,p.filter().state());EXPECT_EQ(f.accepted_count,0);
 for(int i=27;i<77;++i){auto row=sample(i);row.available=false;f=p.next(row);}EXPECT_FALSE(f.valid);EXPECT_TRUE(f.coarse.empty());f=p.next(sample(77));EXPECT_EQ(f.status,2);EXPECT_EQ(f.accepted_count,1);EXPECT_EQ(f.H,0.);EXPECT_FALSE(f.supported);EXPECT_EQ(p.filter().state()[0][1],0.);
}
TEST(SingerSource, FullSuffixCheckedAndDenseAnchorsPreserved)
{
 auto c=curve();auto d=ss::dense(c);ASSERT_EQ(d.size(),201u);for(int i=0;i<21;++i){EXPECT_EQ(op::difference(d[i*10],c[i]),0.);}auto bad=c;bad.back().a.x()+=.001;EXPECT_THROW(ss::dense(bad),std::invalid_argument);
 bad=c;bad.back().q.coeffs()*=2.;EXPECT_THROW(ss::dense(bad),std::invalid_argument);
 bad=c;bad.back().p.x()=NAN;EXPECT_THROW(ss::dense(bad),std::invalid_argument);
 bad=c;bad.pop_back();EXPECT_THROW(ss::dense(bad),std::invalid_argument);
}
TEST(SingerSource, SingerFlowAndQuaternionSignInvariance)
{
 auto c=curve();auto x=c[0];auto y=x;y.q.coeffs()*=-1.;auto a=ss::flow(x,.023),b=ss::flow(y,.023);EXPECT_LE(op::rotation_distance(a.q,b.q),1e-14);EXPECT_NEAR(a.a.x(),x.a.x()*std::exp(-.023/.25),1e-14);auto whole=ss::flow(x,.05),part=ss::flow(ss::flow(x,.023),.027);EXPECT_LE((whole.p-part.p).norm(),2e-14);EXPECT_LE((whole.v-part.v).norm(),2e-14);
 for(double d:{-.001,.051,double(NAN),double(INFINITY)}){EXPECT_THROW(ss::flow(x,d),std::invalid_argument);}
}
TEST(SingerSource, ConditionalEndpointsAndRightAnchorErrors)
{
 auto c=curve();op::Bounds l{.01,.02,.003,.004},r{.02,.03,.004,.005};auto left=ss::conditional_bounds(c[0],c[1],l,r,0.),right=ss::conditional_bounds(c[0],c[1],l,r,.05);EXPECT_EQ(left.p,l.p);EXPECT_EQ(left.v,l.v);EXPECT_EQ(right.r,r.r);EXPECT_EQ(right.w,r.w);auto b=ss::conditional_bounds(c[0],c[1],l,r,.025);auto shifted=c[1];shifted.p.x()+=.01;auto wider=ss::conditional_bounds(c[0],shifted,l,r,.025);EXPECT_GT(wider.p,b.p);op::Bounds bad=l;bad.p=-1.;EXPECT_THROW(ss::conditional_bounds(c[0],c[1],bad,r,.01),std::invalid_argument);
 EXPECT_THROW(ss::conditional_bounds(c[0],c[1],l,r,.051),std::invalid_argument);
}
TEST(SingerSource, FrozenProducerAlwaysH0AndNoCalibrationOutputs)
{
 ss::Producer p("only_observation",7,1);for(int i=0;i<60;++i){auto f=p.next(sample(i));EXPECT_EQ(f.H,0.);if(f.valid){EXPECT_EQ(f.coarse.size(),21u);EXPECT_EQ(f.dense.size(),201u);for(const auto & m:f.dense){EXPECT_TRUE(op::finite(m));}}}
 EXPECT_THROW(ss::Producer("",7,1),std::invalid_argument);
 EXPECT_THROW(ss::Producer("valid",0,1),std::invalid_argument);
}

TEST(SingerSource, FrozenConditionalFixturesWithIndependentTruthEndpoints)
{
 if(std::filesystem::exists("conditional_fixtures.csv")){throw std::runtime_error("refuse existing conditional fixtures");}std::ofstream out("conditional_fixtures.csv");out.exceptions(std::ios::failbit|std::ios::badbit);out<<std::setprecision(17)<<"case,d";for(const auto * side:{"left","right"}){for(int i=0;i<20;++i){out<<','<<side<<i;}}for(const auto * side:{"L","R","bound"}){for(int i=0;i<4;++i){out<<','<<side<<i;}}out<<'\n';
 const auto values=[](const op::Mean & m){return std::array<double,20>{m.tau,m.p.x(),m.p.y(),m.p.z(),m.v.x(),m.v.y(),m.v.z(),m.a.x(),m.a.y(),m.a.z(),m.q.w(),m.q.x(),m.q.y(),m.q.z(),m.w.x(),m.w.y(),m.w.z(),m.alpha.x(),m.alpha.y(),m.alpha.z()};};
 for(int id=0;id<4;++id){auto left=curve()[0];left.a*=id+1;left.alpha*=id+1;auto right=ss::flow(left,.05);if(id&1){right.p+=Eigen::Vector3d(.001,-.002,.003);}if(id&2){right.q=(op::rotation_exp(Eigen::Vector3d(.002,0.,-.001))*right.q).normalized();}
  const Eigen::Vector3d p0=left.p+Eigen::Vector3d(.001,0.,0.),v0=left.v+Eigen::Vector3d(.002,-.001,0.),acc(.5,-.3,.1),omega(.03,-.02,.01);const Eigen::Quaterniond q0=op::rotation_exp(Eigen::Vector3d(.0015,0.,0.))*left.q;
  const auto truth=[&](double d){op::Mean t;t.p=p0+v0*d+.5*acc*d*d;t.v=v0+acc*d;t.q=(op::rotation_exp(omega*d)*q0).normalized();t.w=omega;return t;};
  const auto error=[](const op::Mean & x,const op::Mean & y){return op::Bounds{(x.p-y.p).norm(),(x.v-y.v).norm(),op::rotation_distance(x.q,y.q),(x.w-y.w).norm()};};const auto l=error(left,truth(0.)),r=error(right,truth(.05));
  for(int k=0;k<=50;++k){double d=k*.001;auto b=ss::conditional_bounds(left,right,l,r,d);auto actual=error(k==50?right:ss::flow(left,d),truth(d));EXPECT_LE(actual.p,b.p+1e-14);EXPECT_LE(actual.v,b.v+1e-14);EXPECT_LE(actual.r,b.r+1e-14);EXPECT_LE(actual.w,b.w+1e-14);out<<id<<','<<d;for(const auto & m:{left,right}){for(double v:values(m)){out<<','<<v;}}for(const auto & v:{l,r,b}){out<<','<<v.p<<','<<v.v<<','<<v.r<<','<<v.w;}out<<'\n';}
 }
}

TEST(SingerSource, FiniteOverflowCannotEscapeAsAValidContinuousMeanOrBound)
{
 op::Mean left;left.w.x()=1e300;EXPECT_THROW(ss::flow(left,.02),std::runtime_error);
 left=op::Mean{};left.p.setConstant(std::numeric_limits<double>::max());left.v=left.p;EXPECT_THROW(ss::flow(left,.05),std::runtime_error);
 left=op::Mean{};left.a.x()=1e300;auto right=left;right.tau=.05;op::Bounds b{.01,.02,.003,.004};EXPECT_THROW(ss::conditional_bounds(left,right,b,b,.025),std::runtime_error);
}
