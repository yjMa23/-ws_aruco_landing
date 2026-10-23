// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "enclosure.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <limits>
#include <xmmintrin.h>
using namespace aruco_precision_landing_cpp::union_enclosure_offline;
namespace
{
Model model(int n=2,int id=0) {Model m;m.id=id;m.revision=1;m.problem.columns=n;m.q0=std::vector<double>(n,.1);m.q0[0]=1.;m.scale=std::vector<double>(n,1.);m.shift=2.;m.cosine=.6;m.sine=.8;return m;}
Query query(int n=2,int leaf=0) {Query q;q.leaf=leaf;q.revision=1;q.q=std::vector<double>(n);q.q[0]=1.;return q;}
}
TEST(Union, AffineOriginalAndRotatedBoxes) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_TRUE(f.valid());EXPECT_EQ(f.leaves()[0].rows.size(),4U);EXPECT_LE(f.leaves()[0].projected[0].lo,-1.1);EXPECT_GE(f.leaves()[0].projected[0].hi,1.1);}
TEST(Union, HarmonicInverseIncludesIdentity) {Frame f;f.synchronize(1,1.,1.,1.05,{model(7)});const auto & l=f.leaves()[0];for(int i=0;i<7;++i) {for(int j=0;j<7;++j) {Interval sum;for(int k=0;k<7;++k) {sum=sum+l.forward[i][k]*l.inverse[k][j];}EXPECT_LE(sum.lo,i==j?1.:0.);EXPECT_GE(sum.hi,i==j?1.:0.);}}}
TEST(Union, JacobiNoSequentialFeedback) {const auto c=contract({{Interval(2.),Interval(0.)},{Interval(1.),Interval(1.)}},{.2,.3},{Interval(-1.,1.),Interval(-1.,1.)});EXPECT_LE(c.box[0].lo,-1.);EXPECT_GE(c.box[0].hi,.1);EXPECT_DOUBLE_EQ(c.box[1].hi,1.);EXPECT_EQ(c.upper[0],0);}
TEST(Union, NegativeCoefficientLower) {const auto c=contract({{Interval(-2.)}},{-.4},{Interval(-1.,1.)});EXPECT_LE(c.box[0].lo,.2);EXPECT_GT(c.box[0].lo,.19);EXPECT_EQ(c.lower[0],0);}
TEST(Union, UncertainSignSkipped) {const auto c=contract({{Interval(-1.,1.)}},{-.4},{Interval(-1.,1.)});EXPECT_EQ(c.lower[0],-1);EXPECT_EQ(c.upper[0],-1);}
TEST(Union, ContradictionRejected) {EXPECT_THROW(contract({{Interval(1.)},{Interval(-1.)}},{-2.,-2.},{Interval(-1.,1.)}),std::runtime_error);}
TEST(Union, NegativeCenteredSupport) {const auto s=support({Interval(-4.,-3.)},{Interval(2.)});EXPECT_GE(s.hi,-6.);EXPECT_LT(s.hi,-5.99);}
TEST(Union, WholeTreeTwoCoordinates) {Frame f;auto b=model(2,1);b.q0[1]=.2;f.synchronize(1,1.,1.,1.05,{model(),b});EXPECT_EQ(f.nodes().size(),3U);EXPECT_EQ(f.nodes()[0].members.size(),2U);const auto v=f.bound(0,{query(),query(2,1)},std::vector<double>(4),1.);EXPECT_GE(v.upper,1.);}
TEST(Union, NegativeMultiplierInvalidatesAndRecovers) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});
  EXPECT_THROW(f.bound(0,{query()},{-1.,0.,0.,0.},1.),std::runtime_error);EXPECT_FALSE(f.valid());
  EXPECT_THROW(f.synchronize(1,1.,1.,1.05,{model()}),std::runtime_error);f.synchronize(2,2.,2.,2.05,{model()});EXPECT_TRUE(f.valid());}
TEST(Union, MissingLeafRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model(),model(2,1)});
  EXPECT_THROW(f.bound(0,{query()},std::vector<double>(4),1.),std::runtime_error);}
TEST(Union, DuplicateLeafRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});
  EXPECT_THROW(f.bound(0,{query(),query()},std::vector<double>(4),1.),std::runtime_error);}
TEST(Union, RevisionRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto q=query();q.revision=2;
  EXPECT_THROW(f.bound(0,{q},std::vector<double>(4),1.),std::runtime_error);}
TEST(Union, NonfiniteRejected) {Frame f;auto m=model();m.problem.a={std::numeric_limits<double>::quiet_NaN(),1.};m.problem.b={1.};
  EXPECT_THROW(f.synchronize(1,1.,1.,1.05,{m}),std::runtime_error);EXPECT_FALSE(f.valid());}
TEST(Union, StaleAndDeadlineRejected) {Frame f;
  EXPECT_THROW(f.synchronize(1,1.,1.1,1.2,{model()}),std::runtime_error);f.synchronize(2,2.,2.,2.01,{model()});
  EXPECT_THROW(f.bound(0,{query()},std::vector<double>(4),2.02),std::runtime_error);}
TEST(Union, OutOfOrderRejected) {Frame f;f.synchronize(1,1.,1.01,1.05,{model()});
  EXPECT_THROW(f.bound(0,{query()},std::vector<double>(4),1.),std::runtime_error);}
TEST(Union, RoundingModeRejected) {Frame f;const auto old=_mm_getcsr();_mm_setcsr(old|0x2000);
  EXPECT_THROW(f.synchronize(1,1.,1.,1.05,{model()}),std::runtime_error);_mm_setcsr(old);}
TEST(Union, RevisionZeroIsValid) {Frame f;auto m=model();m.revision=0;f.synchronize(1,1.,1.,1.05,{m});auto q=query();q.revision=0;EXPECT_NO_THROW(f.bound(0,{q},std::vector<double>(4),1.));}
TEST(Union, NonfiniteDirectionRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto q=query();q.q[0]=std::numeric_limits<double>::infinity();
  EXPECT_THROW(f.bound(0,{q},std::vector<double>(4),1.),std::runtime_error);EXPECT_FALSE(f.valid());}
TEST(Union, DuplicateModelRejected) {Frame f;EXPECT_THROW(f.synchronize(1,1.,1.,1.05,{model(),model()}),std::runtime_error);}
TEST(Union, SingularCoordinateRejected) {Frame f;auto m=model(7);m.cosine=0.;m.sine=0.;EXPECT_THROW(f.synchronize(1,1.,1.,1.05,{m}),std::runtime_error);}
TEST(Union, HigherGenerationCannotRewindObservation) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});
  EXPECT_THROW(f.synchronize(2,.9,.9,.95,{model()}),std::runtime_error);EXPECT_FALSE(f.valid());
  f.synchronize(3,2.,2.,2.05,{model()});EXPECT_TRUE(f.valid());f.bound(0,{query()},std::vector<double>(4),2.02);
  EXPECT_THROW(f.synchronize(4,2.01,2.01,2.05,{model()}),std::runtime_error);EXPECT_FALSE(f.valid());
  f.synchronize(5,3.,3.,3.05,{model()});EXPECT_TRUE(f.valid());}
