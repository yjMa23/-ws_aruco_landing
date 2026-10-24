// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "kernel.hpp"
#include <gtest/gtest.h>
#include <stdexcept>
#include <xmmintrin.h>
using namespace aruco_precision_landing_cpp::row_cone_offline;
namespace
{
Model model(int id=0,double scale=1.,double upper=.25) {return {id,0,0,{2,{scale,0.,-scale,0.},{scale*upper,scale}}};}
Query query(int id=0,double sign=1.) {return {id,0,{sign,0.},Interval(0.)};}
Oracle oracle(double point=.25,double weight=1.,int row=0) {Oracle o;o.admitted=true;o.weights.assign(6,0.);o.weights[row]=weight;o.point={Interval(point),Interval(.375)};return o;}
Clock::time_point deadline() {return Clock::now()+std::chrono::seconds(2);}
}
TEST(RowCone, RectangularRankSixKeepsFreeCoordinate) {
  Model m;m.problem.columns=7;m.problem.a.resize(42);m.problem.b.assign(6,.25);for(int k=0;k<6;++k) {m.problem.a[k*7+k]=1.;}
  Frame f;f.synchronize(1,1.,1.,1.05,{m});Query q{0,0,{1.,1.,1.,1.,1.,1.,0.},Interval(0.)};
  auto o=[](int){Oracle x;x.admitted=true;x.weights.assign(20,0.);for(int k=0;k<6;++k) {x.weights[k]=1.;}x.point.assign(7,Interval(.25));x.point[6]=Interval(.375);return x;};
  const auto a=f.solve(0,{q},o,1.,deadline());EXPECT_TRUE(a.tight);q.q[0]=2.;
  const auto b=f.solve(1,{q},[](int)->Oracle{throw std::runtime_error("unexpected new discovery");},1.,deadline());
  EXPECT_TRUE(b.tight);EXPECT_TRUE(b.visits.empty());EXPECT_EQ(b.proofs[0].rows.size(),6U);EXPECT_NEAR(b.upper,1.75,1e-12);EXPECT_EQ(b.lower_group,0);
}
TEST(RowCone, CurrentMatrixChangesWeights) {Frame f;f.synchronize(1,1.,1.,1.05,{model(0,2.,.1),model(1,4.,.3)});const auto r=f.solve(0,{query(),query(1)},[](int i){return oracle(i==0?.1:.3,i==0?.5:.25);},1.,deadline());EXPECT_TRUE(r.tight);EXPECT_NEAR(r.upper,.3,1e-12);EXPECT_NEAR(r.proofs[1].weights[0],.25,1e-12);}
TEST(RowCone, NegativeConeCandidateIsRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});const auto r=f.solve(0,{query(0,-1.)},[](int){return oracle(-1.,1.,1);},1.,deadline());EXPECT_TRUE(r.tight);EXPECT_GT(r.negative_rejections,0);for(double w:r.proofs[0].weights) {EXPECT_GE(w,0.);}}
TEST(RowCone, DirectionOutsideThinSpanNeedsResidual) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto q=query();q.q={1.,1.};const auto r=f.solve(0,{q},[](int){auto o=oracle();o.weights[4]=1.;o.point[1]=Interval(1.);return o;},1.,deadline());EXPECT_TRUE(r.tight);EXPECT_NEAR(r.upper,1.25,1e-12);}
TEST(RowCone, ZeroDirectionUsesStrictOldPoint) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});f.solve(0,{query()},[](int){return oracle();},1.,deadline());const auto r=f.solve(1,{query(0,0.)},[](int)->Oracle{throw std::runtime_error("unexpected");},1.,deadline());EXPECT_TRUE(r.tight);EXPECT_TRUE(r.visits.empty());}
TEST(RowCone, OriginalOracleNegativeInvalidatesFrame) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve(0,{query()},[](int){auto o=oracle();o.weights[1]=-.1;return o;},1.,deadline()),std::runtime_error);EXPECT_FALSE(f.valid());}
TEST(RowCone, BackendFailureAndHigherGenerationRecovery) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve(0,{query()},[](int){auto o=oracle();o.admitted=false;return o;},1.,deadline()),std::runtime_error);EXPECT_FALSE(f.valid());f.synchronize(2,2.,2.,2.05,{model()});EXPECT_TRUE(f.valid());}
TEST(RowCone, DeadlineInvalidatesFrame) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve(0,{query()},[](int){return oracle();},1.,Clock::now()),std::runtime_error);EXPECT_FALSE(f.valid());}
TEST(RowCone, DuplicateQueryRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve(0,{query(),query()},[](int){return oracle();},1.,deadline()),std::runtime_error);}
TEST(RowCone, RevisionRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto q=query();q.revision=1;EXPECT_THROW(f.solve(0,{q},[](int){return oracle();},1.,deadline()),std::runtime_error);}
TEST(RowCone, NonfiniteProblemRejected) {Frame f;auto m=model();m.problem.a[0]=std::numeric_limits<double>::quiet_NaN();EXPECT_THROW(f.synchronize(1,1.,1.,1.05,{m}),std::runtime_error);}
TEST(RowCone, NonfiniteQueryRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});auto q=query();q.q[0]=std::numeric_limits<double>::infinity();EXPECT_THROW(f.solve(0,{q},[](int){return oracle();},1.,deadline()),std::runtime_error);}
TEST(RowCone, StaleRejected) {Frame f;EXPECT_THROW(f.synchronize(1,1.,1.1,1.2,{model()}),std::runtime_error);}
TEST(RowCone, ObservationCannotRewind) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.synchronize(2,.9,.9,.95,{model()}),std::runtime_error);EXPECT_FALSE(f.valid());}
TEST(RowCone, CallCannotRewind) {Frame f;f.synchronize(1,1.,1.01,1.05,{model()});EXPECT_THROW(f.solve(0,{query()},[](int){return oracle();},1.,deadline()),std::runtime_error);}
TEST(RowCone, GroupOrderRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});EXPECT_THROW(f.solve(1,{query()},[](int){return oracle();},1.,deadline()),std::runtime_error);}
TEST(RowCone, PointDoesNotSurviveFrameVersion) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});f.solve(0,{query()},[](int){return oracle();},1.,deadline());f.synchronize(2,2.,2.,2.05,{model()});int calls=0;f.solve(0,{query()},[&](int){++calls;return oracle();},2.,deadline());EXPECT_EQ(calls,1);}
TEST(RowCone, RoundingChangeAfterSynchronizationRejected) {Frame f;f.synchronize(1,1.,1.,1.05,{model()});const auto old=_mm_getcsr();_mm_setcsr(old|0x2000);EXPECT_THROW(f.solve(0,{query()},[](int){return oracle();},1.,deadline()),std::runtime_error);_mm_setcsr(old);EXPECT_FALSE(f.valid());}
TEST(RowCone, EachImmutableQueryFamilyIsEvaluatedOnce) {Frame f;f.synchronize(1,1.,1.,1.05,{model(),model(1,1.,.5)});const auto r=f.solve(0,{query(),query(1)},[](int i){return oracle(i==0?.25:.5);},1.,deadline());EXPECT_TRUE(r.tight);EXPECT_EQ(r.visits.size(),2U);EXPECT_EQ(r.trials,4);EXPECT_EQ(r.factorizations,4);EXPECT_EQ(r.trial_reuses,8);EXPECT_EQ(r.point_dot_calls,2);EXPECT_EQ(r.point_reuses,1);}
TEST(RowCone, LowerTiesKeepFirstOriginalLeaf) {Frame f;f.synchronize(1,1.,1.,1.05,{model(),model(1,1.,.5)});f.solve(0,{query(),query(1)},[](int i){return oracle(i==0?.25:.5);},1.,deadline());auto q=query();q.q[0]=2.;const auto r=f.solve(1,{q,query(1)},[](int)->Oracle{throw std::runtime_error("unexpected discovery");},1.,deadline());EXPECT_TRUE(r.tight);EXPECT_TRUE(r.visits.empty());EXPECT_EQ(r.lower_leaf,0);EXPECT_EQ(r.lower_group,0);}
TEST(RowCone, RejectedConeCandidatesAreNotRecomputed) {Frame f;f.synchronize(1,1.,1.,1.05,{model(),model(1)});const auto r=f.solve(0,{query(0,-1.),query(1,-1.)},[](int){return oracle(-1.,1.,1);},1.,deadline());EXPECT_TRUE(r.tight);EXPECT_EQ(r.trials,4);EXPECT_EQ(r.negative_rejections,2);EXPECT_EQ(r.trial_reuses,4);}
