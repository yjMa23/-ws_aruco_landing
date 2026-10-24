// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "merge.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <set>
namespace o=aruco_precision_landing_cpp::owned_source_offline;
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
namespace
{
p::History history(bool harmonic=false) {p::History h;for(int k=0;k<10;++k) {const double t=k*.1;h.push_back({t,harmonic?.1*std::sin(.7*t):.3+.1*t,.02});}return h;}
void strip(p::Json & j) {if(j.is_object()) {j.erase("whole_s");j.erase("owner_merged");for(auto & v:j) {strip(v);}}else if(j.is_array()) {for(auto & v:j) {strip(v);}}}
p::Json parts(bool harmonic=false,int count=2)
{p::Json out=p::Json::array();for(int i=0;i<count;++i) {p::Axis a(harmonic?2:0,history(harmonic),.9,[](p::Json){},true,true,{},false,p::Ownership{i,count});out.push_back(a.predict(.9,true,true));}return out;}
}
TEST(Owner,DefaultStillProducesWholeAxisAndExplicitOwnerCannotBeDirectlyConsumed)
{
  p::Axis a(0,history(),.9,[](p::Json){},true,true);auto full=a.predict(.9,true,true);auto owned=parts(false,1);
  EXPECT_TRUE(full["complete"].get<bool>());
  EXPECT_FALSE(owned[0]["complete"].get<bool>());
  EXPECT_TRUE(owned[0]["owner_complete"].get<bool>());
  auto merged=o::merge_current(owned,0,.9);strip(full);strip(merged);
  EXPECT_EQ(full.dump(),merged.dump());
}
TEST(Owner,HarmonicUnionAndAllCurrentRowsMatchOriginalLeafByLeaf)
{
  std::map<int,p::Json> expected,actual;auto capture=[](std::map<int,p::Json> & data,const p::ProposalView & v){if(!v.coefficients) {data[v.leaf]={{"a",v.problem.a},{"b",v.problem.b},{"revision",v.revision},{"samples",v.samples}};}};
  p::Axis full(2,history(true),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){capture(expected,v);});full.append({1.,.1*std::sin(.7),.02});auto baseline=full.predict(1.,true,true);p::Json values=p::Json::array();
  for(int i=0;i<3;++i) {p::Axis a(2,history(true),.9,[](p::Json){},true,true,[&](const p::ProposalView & v){capture(actual,v);},false,p::Ownership{i,3});a.append({1.,.1*std::sin(.7),.02});values.push_back(a.predict(1.,true,true));}
  EXPECT_EQ(p::Json(expected).dump(),p::Json(actual).dump());auto merged=o::merge_current(values,2,1.);strip(baseline);strip(merged);
  EXPECT_EQ(baseline.dump(),merged.dump());
}
TEST(Owner,EmptyShardIsAccountedForRatherThanClassifiedAsEmptyWholeSource)
{
  auto v=parts();
  EXPECT_TRUE(v[1]["owner_empty"].get<bool>());
  EXPECT_TRUE(v[1]["owner_complete"].get<bool>());
  EXPECT_TRUE(o::merge_current(v,0,.9)["complete"].get<bool>());
}
TEST(Owner,MissingAndDuplicateOwnersAreRejected)
{
  auto v=parts();auto missing=v;missing.erase(1);
  EXPECT_THROW(o::merge_current(missing,0,.9),std::invalid_argument);
  v[1]=v[0];
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
}
TEST(Owner,WrongSamplesTimeAndPopulationAreRejected)
{
  auto v=parts();v[1]["samples"]=11;
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
  v=parts();v[1]["origin"]=1.;
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
  v=parts();v[1]["population"]={0,1};
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
}
TEST(Owner,LocalFailureAndNonfiniteBoundsCannotProduceWholePrediction)
{
  auto v=parts();v[0]["owner_complete"]=false;
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
  v=parts();v[0]["current_upper"][0]=std::numeric_limits<double>::infinity();
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
}
TEST(Owner,WrongPartitionAndNoncurrentOwnerQueryAreRejected)
{
  EXPECT_THROW((p::Axis(0,history(),.9,[](p::Json){},true,true,{},false,p::Ownership{2,2})),std::invalid_argument);
  p::Axis a(0,history(),.9,[](p::Json){},true,true,{},false,p::Ownership{0,1});
  EXPECT_THROW(a.predict(.9,true,false),std::invalid_argument);
}
TEST(Owner,HashIncludesFullRowsAndSignedZero)
{
  aruco_precision_landing_cpp::native_support_offline::Problem a{2,{0.,1.},{1.}},b=a;
  EXPECT_EQ(o::fingerprint(a),o::fingerprint(b));b.a[0]=-0.;
  EXPECT_NE(o::fingerprint(a),o::fingerprint(b));b=a;b.b[0]=2.;
  EXPECT_NE(o::fingerprint(a),o::fingerprint(b));
}
TEST(Owner,GenerationMissingModelAndCausalTimeAreChecked)
{
  auto v=parts();v[1]["generation"]=1;
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
  v=parts();v[0]["retained"]=p::Json::array();
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
  v=parts();
  EXPECT_THROW(o::merge_current(v,0,.8),std::invalid_argument);
  EXPECT_THROW(o::merge_current(v,0,2.),std::invalid_argument);
}
TEST(Owner,ExclusionCannotReplaceMissingModelWithoutStrictCertificate)
{
  auto v=parts();const auto id=v[0]["retained"][0]["id"];v[0]["retained"]=p::Json::array();v[0]["owner_empty"]=true;
  v[0]["excluded"]={{{"id",id},{"samples",10},{"revision",0},{"bound",1.},{"weights",{0.}},
    {"problem",{{"columns",2},{"a",{0.,0.}},{"b",{1.}}}}}};
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
  v[0]["excluded"][0]["weights"]={-1.};
  EXPECT_THROW(o::merge_current(v,0,.9),std::invalid_argument);
}
TEST(Owner,OwnerCountsAreBalancedAndEveryLeafHasExactlyOneOwner)
{
  auto v=parts(true,3);std::set<int> ids;std::size_t low=1000000,high=0;
  for(const auto & p:v) {const auto n=p["assigned"].size();low=std::min(low,n);high=std::max(high,n);for(const auto & id:p["assigned"]) {EXPECT_TRUE(ids.insert(id.get<int>()).second);}}
  EXPECT_LE(high-low,1U);
  EXPECT_EQ(ids.size(),v[0]["population"].size());
}
TEST(Owner,NonNearestEnvironmentAndMalformedMatrixAreRejected)
{
  auto v=parts();const int old=std::fegetround();
  ASSERT_EQ(std::fesetround(FE_UPWARD),0);
  EXPECT_THROW(o::merge_current(v,0,.9),std::runtime_error);
  ASSERT_EQ(std::fesetround(old),0);
  using P=aruco_precision_landing_cpp::native_support_offline::Problem;
  EXPECT_THROW(o::fingerprint(P{2,{1.},{1.}}),std::invalid_argument);
  EXPECT_THROW(o::fingerprint(P{2,{0.,1.},{std::numeric_limits<double>::quiet_NaN()}}),std::invalid_argument);
}
