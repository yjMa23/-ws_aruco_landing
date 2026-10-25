// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_row_cone_offline/kernel.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <cstring>
#include <xmmintrin.h>
namespace r=aruco_precision_landing_cpp::row_cone_offline;
namespace
{
r::Clock::time_point end() {return r::Clock::now()+std::chrono::seconds(1);}
r::Model model(int n=2,int id=10)
{
  r::Problem p;p.columns=n;p.a.assign(2*n*n,0.);p.b.assign(2*n,0.);
  for(int k=0;k<n;++k) {p.a[2*k*n+k]=2.;p.a[(2*k+1)*n+k]=-2.;}return {id,2,9,p};
}
r::Query query(int n=2,int leaf=0,double sign=1.) {std::vector<double> q(n,0.);q[0]=sign;return {leaf,9,q,r::Interval()};}
void bind(r::Frame & f,int n=2) {f.synchronize(1,1.,1.,1.05,{model(n)});}
void seed(r::Frame & f,int n=2,int group=0,double now=1.)
{
  const auto result=f.solve(group,{query(n)},[&](int) {r::Oracle o;o.admitted=true;o.weights.assign(4*n,0.);o.weights[0]=.5;o.point.assign(n,r::Interval());return o;},now,end(),{},true,false,true);ASSERT_TRUE(result.tight);
}
void no_claim(const r::Result & out)
{
  EXPECT_FALSE(out.tight);EXPECT_EQ(out.lower,-std::numeric_limits<double>::infinity());EXPECT_EQ(out.lower_leaf,-1);EXPECT_EQ(out.lower_group,-1);
  EXPECT_TRUE(out.visits.empty());EXPECT_TRUE(out.lower_requests.empty());EXPECT_EQ(out.point_dot_calls,0);EXPECT_EQ(out.point_reuses,0);
}
void check(const r::Model & m,const r::Query & q,const r::Proof & proof)
{
  ASSERT_EQ(proof.rows.size(),proof.weights.size());std::vector<long double> residual(q.q.begin(),q.q.end());long double upper=q.constant.hi;
  for(std::size_t j=0;j<proof.rows.size();++j) {const int row=proof.rows[j];const double w=proof.weights[j];ASSERT_TRUE(std::isfinite(w));ASSERT_GE(w,0.);ASSERT_GE(row,0);ASSERT_LT(row,static_cast<int>(m.problem.b.size())+2*m.problem.columns);
    if(row<static_cast<int>(m.problem.b.size())) {upper+=static_cast<long double>(w)*m.problem.b[row];for(int k=0;k<m.problem.columns;++k) {residual[k]-=static_cast<long double>(w)*m.problem.a[row*m.problem.columns+k];}}
    else {upper+=w;residual[(row-m.problem.b.size())/2]-=static_cast<long double>(w)*((row-m.problem.b.size())%2?-1.:1.);}}
  for(std::size_t k=0;k<residual.size();++k) {upper+=std::abs(residual[k]);ASSERT_LE(proof.residual[k].lo,residual[k]);ASSERT_GE(proof.residual[k].hi,residual[k]);}EXPECT_GE(static_cast<long double>(proof.upper),upper);
}
}
TEST(DemandProposal,ColdBoxInTwoAndSevenDimensionsHasNoDiscoveryOrNonemptyClaim)
{
  for(int n:{2,7}) {r::Frame f;bind(f,n);auto q=query(n);q.q[0]=2.;q.q[1]=-3.;q.constant=r::Interval(.25);const auto out=f.proposal({q},1.,end());no_claim(out);ASSERT_EQ(out.proofs.size(),1U);EXPECT_EQ(out.proofs[0].family,-1);EXPECT_TRUE(out.proofs[0].rows.empty());EXPECT_NEAR(out.upper,5.25,1e-13);EXPECT_EQ(out.trials,0);EXPECT_EQ(out.factorizations,0);EXPECT_TRUE(f.families().empty());EXPECT_TRUE(f.valid());check(model(n),q,out.proofs[0]);}
}
TEST(DemandProposal,CompleteNegativeFamilyKeepsEveryMassAndOriginalRows)
{
  for(int n:{2,7}) {r::Frame f;bind(f,n);seed(f,n);const auto count=f.families().size();const auto q=query(n,0,-1.);const auto out=f.proposal({q},1.,end());no_claim(out);ASSERT_EQ(out.proofs.size(),1U);const auto & p=out.proofs[0];EXPECT_EQ(p.rows,std::vector<int>({1}));EXPECT_EQ(p.weights,std::vector<double>({.5}));EXPECT_EQ(p.signed_weights,std::vector<double>({-.5}));EXPECT_LE(p.upper,1e-12);EXPECT_GT(out.completed_trials,0);EXPECT_EQ(f.families().size(),count);check(model(n),q,p);}
}
TEST(DemandProposal,CachedQrAndOwnedResultSurviveOtherQueriesAndGeneration)
{
  for(int n:{2,7}) {r::Frame f;bind(f,n);seed(f,n);const auto saved=f.proposal({query(n,0,-1.)},1.,end());const auto again=f.proposal({query(n,0,-1.)},1.,end());EXPECT_EQ(again.factorizations,0);EXPECT_EQ(again.completion_preparations,0);
    for(int k=0;k<20;++k) {f.proposal({query(n,0,k+1.)},1.,end());}f.synchronize(2,2.,2.,2.05,{model(n)});EXPECT_TRUE(f.families().empty());const auto cold=f.proposal({query(n,0,-1.)},2.,end());EXPECT_EQ(cold.proofs[0].family,-1);EXPECT_EQ(saved.proofs[0].rows,std::vector<int>({1}));EXPECT_EQ(saved.proofs[0].signed_weights,std::vector<double>({-.5}));}
}
TEST(DemandProposal,ProposalDoesNotConsumeSolveGroupOrReusePoints)
{
  r::Frame f;bind(f);f.proposal({query()},1.,end());seed(f);const auto out=f.proposal({query()},1.,end());no_claim(out);seed(f,2,1);EXPECT_TRUE(f.valid());
}
TEST(DemandProposal,NoFamilyCanBeBorrowedAcrossAxisOrShape)
{
  r::Frame f;auto other=model(2,20);other.axis=4;f.synchronize(1,1.,1.,1.05,{model(),other});seed(f);const auto out=f.proposal({query(2,1,-1.)},1.,end());EXPECT_EQ(out.trials,0);EXPECT_EQ(out.proofs[0].family,-1);EXPECT_NEAR(out.upper,1.,1e-13);
}
TEST(DemandProposal,ResultsSortedByOriginalIdAndProofLeafRetained)
{
  r::Frame f;f.synchronize(1,1.,1.,1.05,{model(2,20),model(2,10)});const auto out=f.proposal({query(2,0),query(2,1)},1.,end());ASSERT_EQ(out.proofs.size(),2U);EXPECT_EQ(out.proofs[0].leaf,1);EXPECT_EQ(out.proofs[1].leaf,0);no_claim(out);
}
TEST(DemandProposal,ContradictoryPhysicalRowsDoNotTurnBoxProposalIntoNonemptyProof)
{
  r::Frame f;auto m=model();m.problem.b[0]=-3.;f.synchronize(1,1.,1.,1.05,{m});const auto out=f.proposal({query()},1.,end());no_claim(out);EXPECT_TRUE(f.valid());EXPECT_EQ(out.proofs[0].family,-1);
}
TEST(DemandProposal,AnalyticZeroDoesNotProducePointOrHealInvalidFrame)
{
  r::Frame f;bind(f);const auto out=f.proposal({query(2,0,0.)},1.,end());EXPECT_NEAR(out.upper,0.,1e-300);no_claim(out);EXPECT_TRUE(out.proofs[0].rows.empty());auto bad=query();bad.revision=0;
  EXPECT_THROW(f.proposal({bad},1.,end()),std::runtime_error);EXPECT_FALSE(f.valid());
  EXPECT_THROW(f.proposal({query(2,0,0.)},1.,end()),std::runtime_error);EXPECT_FALSE(f.valid());
}
TEST(DemandProposal,MissingEmptyDuplicateAndInvalidLeafLatchFailure)
{
  for(int kind=0;kind<4;++kind) {r::Frame f;bind(f);std::vector<r::Query> q{query()};if(kind==0) {q.clear();}if(kind==1) {q.push_back(q[0]);}if(kind==2) {q[0].leaf=-1;}if(kind==3) {q[0].leaf=1;}
    EXPECT_THROW(f.proposal(q,1.,end()),std::runtime_error);EXPECT_FALSE(f.valid());}
}
TEST(DemandProposal,ShapeRevisionAndMixedCohortAreRejected)
{
  for(int kind=0;kind<4;++kind) {r::Frame f;auto m=model(7,20);if(kind==3) {m=model(2,20);m.axis=4;}f.synchronize(1,1.,1.,1.05,{model(),m});auto q=query();std::vector<r::Query> values{q};if(kind==0) {values[0].q.pop_back();}if(kind==1) {++values[0].revision;}if(kind>=2) {values.push_back(query(kind==2?7:2,1));}
    EXPECT_THROW(f.proposal(values,1.,end()),std::runtime_error);EXPECT_FALSE(f.valid());}
}
TEST(DemandProposal,NonfiniteQueryAndInvalidConstantRejected)
{
  for(double value:{NAN,INFINITY,-INFINITY}) {r::Frame f;bind(f);auto q=query();q.q[0]=value;
  EXPECT_THROW(f.proposal({q},1.,end()),std::runtime_error);EXPECT_FALSE(f.valid());}
  for(int kind=0;kind<3;++kind) {r::Frame f;bind(f);auto q=query();if(kind==0) {q.constant.lo=NAN;}if(kind==1) {q.constant.hi=INFINITY;}if(kind==2) {q.constant.lo=1.;}
    EXPECT_THROW(f.proposal({q},1.,end()),std::runtime_error);EXPECT_FALSE(f.valid());}
}
TEST(DemandProposal,StaleTimeReversalExpiryAndNonfiniteClockLatchFailure)
{
  for(double now:{.99,1.051,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}) {r::Frame f;bind(f);
  EXPECT_THROW(f.proposal({query()},now,end()),std::runtime_error);EXPECT_FALSE(f.valid());}
  r::Frame f;f.synchronize(1,1.,1.,1.01,{model()});
  EXPECT_THROW(f.proposal({query()},1.02,end()),std::runtime_error);EXPECT_FALSE(f.valid());
}
TEST(DemandProposal,ProposalClockCannotRewindAcrossSolve)
{
  r::Frame f;bind(f);f.proposal({query()},1.01,end());
  EXPECT_THROW(seed(f,2,0,1.),std::runtime_error);EXPECT_FALSE(f.valid());
}
TEST(DemandProposal,DeadlineAndAllFloatingPointModesAreRejected)
{
  r::Frame f;bind(f);
  EXPECT_THROW(f.proposal({query()},1.,r::Clock::now()),std::runtime_error);EXPECT_FALSE(f.valid());
  for(unsigned mask:{0x2000U,0x4000U,0x6000U,0x8000U,0x0040U}) {r::Frame g;bind(g);const auto old=_mm_getcsr();_mm_setcsr(old|mask);
  EXPECT_THROW(g.proposal({query()},1.,end()),std::runtime_error);_mm_setcsr(old);EXPECT_FALSE(g.valid());}
}
TEST(DemandProposal,OwnedModelLifetimeAndWrongPointerFollowOriginalContract)
{
  r::Frame f;auto owned=std::make_shared<const std::vector<r::Model>>(std::vector<r::Model>{model()});std::weak_ptr<const std::vector<r::Model>> weak=owned;f.synchronize(1,1.,1.,1.05,*owned,owned);owned.reset();EXPECT_FALSE(weak.expired());const auto out=f.proposal({query()},1.,end());EXPECT_EQ(out.proofs.size(),1U);f.synchronize(2,2.,2.,2.05,{model()});EXPECT_TRUE(weak.expired());
  auto other=std::make_shared<const std::vector<r::Model>>(std::vector<r::Model>{model()});
  EXPECT_THROW(f.synchronize(3,3.,3.,3.05,{model()},other),std::runtime_error);EXPECT_FALSE(f.valid());
}
TEST(DemandProposal,FailedSolveCannotBeHealedByProposalAndOnlyFreshGenerationRecovers)
{
  r::Frame f;bind(f);
  EXPECT_THROW(f.solve(0,{query()},[](int){return r::Oracle{};},1.,end()),std::runtime_error);EXPECT_FALSE(f.valid());
  EXPECT_THROW(f.proposal({query()},1.,end()),std::runtime_error);
  f.synchronize(2,2.,2.,2.05,{model()});EXPECT_TRUE(f.valid());no_claim(f.proposal({query()},2.,end()));
}
TEST(DemandProposal,FourRowNegativeExpansionRetainsOriginalThreeRhsTerms)
{
  const r::Problem p{7,{-1.,-1.,-1.,0.,0.,0.,0.,-1.,1.,1.,0.,0.,0.,0.,1.,-1.,1.,0.,0.,0.,0.,1.,1.,-1.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,1.,0.,0.,0.,0.,0.,0.,-1.},{0.,0.,0.,0.,1.,1.}};
  r::Frame f;f.synchronize(1,1.,1.,1.05,{{10,2,9,p}});auto q=query(7);q.q={-1.,-1.,-1.,0.,0.,0.,0.};const auto seeded=f.solve(0,{q},[&](int) {r::Oracle o;o.admitted=true;o.weights.assign(20,0.);o.weights[0]=1.;o.point.assign(7,r::Interval());return o;},1.,end(),{},true,false,true);ASSERT_TRUE(seeded.tight);
  for(auto & v:q.q) {v=-v;}const auto out=f.proposal({q},1.,end());ASSERT_EQ(out.proofs.size(),1U);EXPECT_EQ(out.proofs[0].rows,std::vector<int>({1,2,3}));for(double w:out.proofs[0].weights) {EXPECT_NEAR(w,1.,1e-14);}EXPECT_NEAR(out.upper,0.,1e-12);check({10,2,9,p},q,out.proofs[0]);no_claim(out);
}
TEST(DemandProposal,UnsupportedNegativeFamilyFallsBackToCertifiedResidualInsteadOfClipping)
{
  r::Model m{10,2,9,{2,{1.,0.,0.,1.,0.,-1.},{0.,1.,1.}}};r::Frame f;f.synchronize(1,1.,1.,1.05,{m});const auto seeded=f.solve(0,{query()},[](int) {r::Oracle o;o.admitted=true;o.weights.assign(7,0.);o.weights[0]=1.;o.point.assign(2,r::Interval());return o;},1.,end(),{},true,false,true);ASSERT_TRUE(seeded.tight);
  const auto q=query(2,0,-1.);const auto out=f.proposal({q},1.,end());EXPECT_NEAR(out.upper,1.,1e-13);EXPECT_GT(out.completed_trials,0);check(m,q,out.proofs[0]);no_claim(out);
}
TEST(DemandProposal,PartialSpanAndChangedCurrentMatrixKeepFullResidual)
{
  for(double scale:{2.,4.}) {auto m=model();m.problem.a[0]=scale;m.problem.a[2]=-scale;r::Frame f;f.synchronize(1,1.,1.,1.05,{m});const auto result=f.solve(0,{query()},[&](int) {r::Oracle o;o.admitted=true;o.weights.assign(8,0.);o.weights[0]=1./scale;o.point.assign(2,r::Interval());return o;},1.,end(),{},true,false,true);ASSERT_TRUE(result.tight);
    auto q=query();q.q={-3.,.125};const auto out=f.proposal({q},1.,end());EXPECT_NEAR(out.upper,.125,1e-13);check(m,q,out.proofs[0]);EXPECT_NEAR(out.proofs[0].weights[0],3./scale,1e-14);}
}
TEST(DemandProposal,OverflowRevokesFrameRatherThanPublishingNonfiniteBound)
{
  r::Frame f;bind(f);auto q=query();q.q={1e308,1e308};
  EXPECT_THROW(f.proposal({q},1.,end()),std::runtime_error);EXPECT_FALSE(f.valid());
}
