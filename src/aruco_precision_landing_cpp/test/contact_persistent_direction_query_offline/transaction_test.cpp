// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_persistent_forest_offline/persistent_axis.hpp"
#include "../contact_demand_witness_offline/backend.hpp"
#include <gtest/gtest.h>
#include <cfenv>
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
namespace d=aruco_precision_landing_cpp::demand_witness_offline;
namespace
{
p::History history() {p::History h;for(int i=0;i<10;++i) {h.push_back({i*.1,.3+.1*i*.1,.02});}return h;}
struct Current
{
  int leaf{-1};std::size_t revision{};aruco_precision_landing_cpp::native_support_offline::Problem problem;
  void capture(const p::ProposalView & v) {if(!v.coefficients) {leaf=v.leaf;revision=v.revision;problem=v.problem;}}
};
}
TEST(PersistentDirection,CurrentOriginalStateProducesActualCertificate)
{
  Current c;p::Axis a(0,history(),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){c.capture(v);});
  a.predict(.9,true,true);const auto r=a.support_current(c.leaf,10,c.revision,.9,.9,c.problem,{1.,0.});
  EXPECT_EQ(r.physical_rows+4,c.problem.b.size());EXPECT_LE(r.initial_rows,r.physical_rows);EXPECT_TRUE(std::isfinite(r.raw.upper));EXPECT_EQ(r.numeric.size(),2U);
}
TEST(PersistentDirection,CurrentPredictionRequiredAfterInitializationAndAppend)
{
  Current c;p::Axis a(0,history(),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){c.capture(v);});
  EXPECT_THROW(a.support_current(0,10,0,.9,.9,c.problem,{1.,0.}),std::logic_error);
  a.predict(.9,true,true);a.append({1.,.4,.02});
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.9,.9,c.problem,{1.,0.}),std::logic_error);
  a.predict(1.,true,true);EXPECT_NO_THROW(a.support_current(c.leaf,11,c.revision,1.,1.,c.problem,{1.,0.}));
}
TEST(PersistentDirection,WrongSamplesRevisionTimeAndFullRowsAreRejected)
{
  Current c;p::Axis a(0,history(),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){c.capture(v);});a.predict(.9,true,true);
  EXPECT_THROW(a.support_current(c.leaf,11,c.revision,.9,.9,c.problem,{1.,0.}),std::invalid_argument);
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision+1,.9,.9,c.problem,{1.,0.}),std::invalid_argument);
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.8,.9,c.problem,{1.,0.}),std::invalid_argument);
  auto wrong=c.problem;wrong.b[0]+=.001;
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.9,.9,wrong,{1.,0.}),std::invalid_argument);
}
TEST(PersistentDirection,StaleNonfiniteAndMissingLeafAreRejected)
{
  Current c;p::Axis a(0,history(),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){c.capture(v);});a.predict(.9,true,true);
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.9,.951,c.problem,{1.,0.}),std::invalid_argument);
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.9,.9,c.problem,{NAN,0.}),std::invalid_argument);
  EXPECT_THROW(a.support_current(-1,10,c.revision,.9,.9,c.problem,{1.,0.}),std::invalid_argument);
}
TEST(PersistentDirection,ActualProviderKeepsStableBoxIndicesAndStrictLower)
{
  Current c;p::Axis a(0,history(),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){c.capture(v);});a.predict(.9,true,true);a.append({1.,.4,.02});a.predict(1.,true,true);
  std::vector<d::Model> models{{0,0,c.revision,c.problem}};int calls=0;
  d::Backend b(models,[&](int leaf,const std::vector<double> & q){EXPECT_EQ(leaf,0);++calls;const auto r=a.support_current(c.leaf,11,c.revision,1.,1.,c.problem,q);return d::ExistingUpper{r.raw,r.numeric,r.initial_rows,r.physical_rows};});
  const auto deadline=d::Clock::now()+std::chrono::seconds(1);auto u=b.upper(0,{1.,0.},deadline);EXPECT_TRUE(u.oracle.admitted);EXPECT_EQ(calls,1);EXPECT_EQ(u.oracle.weights.size(),c.problem.b.size()+4);EXPECT_EQ(u.physical_rows,c.problem.b.size()-4);
  auto l=b.lower(0,{1.,0.},deadline);EXPECT_TRUE(l.admitted);EXPECT_EQ(l.point.size(),2U);
}
TEST(PersistentDirection,DeferredInitializationCannotSupplyLiveState)
{
  p::Axis a(0,history(),.9,[](p::Json){},true,true,{},true);
  EXPECT_THROW(a.support_current(0,10,0,.9,.9,{},{}),std::logic_error);
}
TEST(PersistentDirection,SignedZeroMatrixIdentityIsNotSilentlyChanged)
{
  Current c;p::Axis a(0,history(),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){c.capture(v);});a.predict(.9,true,true);auto changed=c.problem;
  auto i=std::find(changed.a.begin(),changed.a.end(),0.);ASSERT_NE(i,changed.a.end());*i=-*i;
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.9,.9,changed,{1.,0.}),std::invalid_argument);
}
TEST(PersistentDirection,NoncurrentPredictionCannotQualifyLiveQuery)
{
  Current c;p::Axis a(0,history(),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){c.capture(v);});a.predict(.9,true,true);a.append_many({});
  EXPECT_NO_THROW(a.support_current(c.leaf,10,c.revision,.9,.9,c.problem,{1.,0.}));
  a.predict(.9,true,false);
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.9,.9,c.problem,{1.,0.}),std::logic_error);
}
TEST(PersistentDirection,OriginalProviderFailureIsRetainedAndLatchedWithoutRetry)
{
  aruco_precision_landing_cpp::native_support_offline::Problem p{2,{1.,0.,-1.,0.,1.,0.,-1.,0.,0.,1.,0.,-1.},{1.,1.,1.,1.,1.,1.}};int calls=0;
  d::Backend b({{0,0,0,p}},[&](int,const std::vector<double> &) {++calls;d::ExistingUpper x;x.initial_rows=x.physical_rows=2;x.raw.fallback.backend_attempted=true;x.raw.fallback.backend.valid=false;x.raw.fallback.backend.status=2;return x;});
  const auto deadline=d::Clock::now()+std::chrono::seconds(1);auto r=b.upper(0,{1.,0.},deadline);EXPECT_FALSE(r.oracle.admitted);EXPECT_TRUE(r.raw.fallback.backend_attempted);EXPECT_EQ(r.raw.fallback.backend.status,2);
  EXPECT_FALSE(b.upper(0,{1.,0.},deadline).oracle.admitted);EXPECT_EQ(calls,1);EXPECT_FALSE(b.lower(0,{1.,0.},deadline).phase_called);
}
TEST(PersistentDirection,IncorrectPhysicalRowMetadataDoesNotCreateCertificate)
{
  aruco_precision_landing_cpp::native_support_offline::Problem p{2,{}, {}};
  d::Backend b({{0,0,0,p}},[](int,const std::vector<double> &) {return d::ExistingUpper{};});
  const auto r=b.upper(0,{1.,0.},d::Clock::now()+std::chrono::seconds(1));EXPECT_FALSE(r.oracle.admitted);EXPECT_EQ(r.reason,"EXISTING_ROW_IDENTITY");
}
TEST(PersistentDirection,InvalidRoundingEnvironmentLatchesFailure)
{
  Current c;p::Axis a(0,history(),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){c.capture(v);});a.predict(.9,true,true);
  const int saved=std::fegetround();std::fesetround(FE_DOWNWARD);
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.9,.9,c.problem,{1.,0.}),std::runtime_error);
  std::fesetround(saved);
  EXPECT_THROW(a.support_current(c.leaf,10,c.revision,.9,.9,c.problem,{1.,0.}),std::logic_error);
}
