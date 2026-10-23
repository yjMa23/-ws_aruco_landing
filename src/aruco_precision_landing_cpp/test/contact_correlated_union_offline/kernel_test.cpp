// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "kernel.hpp"
#include <gtest/gtest.h>
#include <stdexcept>
#include <xmmintrin.h>
using namespace aruco_precision_landing_cpp::correlated_union_offline;
namespace
{
Model model(int id=0,double lower=-1.,double upper=1.,int n=2)
{
  Model m;m.id=id;m.problem.columns=n;m.problem.a.resize(2*n);m.problem.a[0]=1.;m.problem.a[n]=-1.;m.problem.b={upper,-lower};return m;
}
Query query(int leaf=0,double sign=1.,double constant=0.,int n=2)
{Query q;q.leaf=leaf;q.q.resize(n);q.q[0]=sign;q.constant=Interval(constant);return q;}
Oracle oracle(double lower=1.,int n=2,int row=0)
{Oracle o;o.weights.resize(2+2*n);o.weights[row]=1.;o.lower=Interval(lower);return o;}
}
TEST(Correlated, AffineCorrelationBeforeMax) {Frame f;f.synchronize(1,1.,1.,1.05,{model(0,0.,0.),model(1,1.,1.)});const auto r=f.solve({query(0,1.,1.),query(1)},[](int){return oracle(1.);},1.);EXPECT_TRUE(r.tight);EXPECT_EQ(r.visits.size(),1U);EXPECT_LE(r.upper,1.+1e-12);EXPECT_LT(r.upper,2.);}
TEST(Correlated, LargestUpperDeterminesNextVisit) {Frame f;f.synchronize(1,1.,1.,1.05,{model(0,0.,0.),model(1)});std::vector<int> order;const auto r=f.solve({query(),query(1)},[&](int i){order.push_back(i);return oracle(i==0?0.:1.);},1.);EXPECT_EQ(order,(std::vector<int>{0,1}));EXPECT_TRUE(r.tight);}
TEST(Correlated, NegativeDirection) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto r=f.solve({query(0,-1.)},[](int){return oracle(1.,2,1);},1.);EXPECT_TRUE(r.tight);EXPECT_GE(r.upper,1.);}
TEST(Correlated, ImplicitUnitboxResidual) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto q=query();q.q={0.,1.};auto r=f.solve({q},[](int){return oracle(1.,2,4);},1.);EXPECT_TRUE(r.tight);EXPECT_GE(r.upper,1.);}
TEST(Correlated, SevenDimensions) {Frame f;f.synchronize(1,1.,1.,1.05,{model(0,-1.,1.,7)});auto r=f.solve({query(0,1.,0.,7)},[](int){return oracle(1.,7);},1.);EXPECT_TRUE(r.tight);EXPECT_EQ(r.proofs[0].residual.size(),7U);}
TEST(Correlated, ZeroDirection) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto q=query(0,0.,2.);auto r=f.solve({q},[](int){auto o=oracle(2.);o.weights.assign(6,0.);return o;},1.);EXPECT_TRUE(r.tight);EXPECT_GE(r.upper,2.);EXPECT_LE(r.upper,2.+1e-12);}
TEST(Correlated, NegativeWeightFailsWithoutClipping) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve({query()},[](int){auto o=oracle();o.weights[1]=-.1;return o;},1.),std::runtime_error);EXPECT_FALSE(f.valid());}
TEST(Correlated, OracleFailureAndRecovery) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve({query()},[](int)->Oracle{throw std::runtime_error("solver failure");},1.),std::runtime_error);EXPECT_FALSE(f.valid());f.synchronize(2,2.,2.,2.05,{model()});EXPECT_TRUE(f.valid());}
TEST(Correlated, ContradictoryLowerRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve({query()},[](int){return oracle(3.);},1.),std::runtime_error);}
TEST(Correlated, DuplicateQueryRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve({query(),query()},[](int){return oracle();},1.),std::runtime_error);}
TEST(Correlated, MissingQueryRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model(),model(1)});EXPECT_THROW(f.solve({query()},[](int){return oracle();},1.),std::runtime_error);}
TEST(Correlated, RevisionMismatchRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto q=query();q.revision=1;EXPECT_THROW(f.solve({q},[](int){return oracle();},1.),std::runtime_error);}
TEST(Correlated, NonfiniteRejected) {Frame f;auto m=model();m.problem.a[0]=std::numeric_limits<double>::infinity();EXPECT_THROW(f.synchronize(1,1.,1.,1.05,{m}),std::runtime_error);}
TEST(Correlated, StaleRejected) {Frame f;EXPECT_THROW(f.synchronize(1,1.,1.1,1.2,{model()}),std::runtime_error);}
TEST(Correlated, DeadlineRejected) {Frame f;f.synchronize(1,1.,1.,1.01,{model()});EXPECT_THROW(f.solve({query()},[](int){return oracle();},1.02),std::runtime_error);}
TEST(Correlated, ObservationCannotRewindWithHigherGeneration) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.synchronize(2,.9,.9,.95,{model()}),std::runtime_error);EXPECT_FALSE(f.valid());f.synchronize(3,2.,2.,2.05,{model()});EXPECT_TRUE(f.valid());}
TEST(Correlated, CallCannotRewind) {Frame f;f.synchronize(1,1.,1.01,1.05,{model()});EXPECT_THROW(f.solve({query()},[](int){return oracle();},1.),std::runtime_error);}
TEST(Correlated, WrongPartitionRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model(),model(1,-1.,1.,7)});EXPECT_THROW(f.solve({query(),query(1,1.,0.,7)},[](int){return oracle();},1.),std::runtime_error);}
TEST(Correlated, RoundingEnvironmentRejected) {Frame f;const auto old=_mm_getcsr();_mm_setcsr(old|0x2000);EXPECT_THROW(f.synchronize(1,1.,1.,1.05,{model()}),std::runtime_error);_mm_setcsr(old);}
TEST(Correlated, RoundingChangeAfterSynchronizationRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});const auto old=_mm_getcsr();_mm_setcsr(old|0x2000);EXPECT_THROW(f.solve({query()},[](int){return oracle();},1.),std::runtime_error);_mm_setcsr(old);EXPECT_FALSE(f.valid());}
