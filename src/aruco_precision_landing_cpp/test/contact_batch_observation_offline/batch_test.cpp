// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_persistent_forest_offline/persistent_axis.hpp"
#include <gtest/gtest.h>
#include <set>
#include <stdexcept>
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
using Measurement=aruco_precision_landing_cpp::incremental_halfspace_offline::Measurement;
namespace
{
p::History history(bool harmonic=false)
{p::History out;for(int i=0;i<10;++i) {const double t=.1*i;out.push_back({t,harmonic?.1*std::sin(.7*t):.3+.1*t,.02});}return out;}
void strip(p::Json & x)
{
  static const std::set<std::string> clocks{"whole_s","build_s","refined_build_s","prepare_s","solve_s","certify_s","total_s","cache_s","basis_s","scan_s","pivot_s","backend_whole_s"};
  if(x.is_object()) {for(auto it=x.begin();it!=x.end();) {if(clocks.count(it.key())) {it=x.erase(it);}else {strip(it.value());++it;}}}
  else if(x.is_array()) {for(auto & v:x) {strip(v);}}
}
std::vector<Measurement> extra(bool harmonic=false)
{std::vector<Measurement> out;for(int i=10;i<14;++i) {const double t=.1*i;out.push_back({t,harmonic?.1*std::sin(.7*t):.3+.1*t,.02});}return out;}
}
TEST(BatchObservation,AffineFinalPredictionAndAllEventsMatchIndividualAppend)
{
  std::vector<p::Json> x,y;p::Axis one(0,history(),.9,[&](p::Json e){x.push_back(e);},true,true),many(0,history(),.9,[&](p::Json e){y.push_back(e);},true,true);
  for(const auto & m:extra()) {one.append(m);}many.append_many(extra());auto a=one.predict(1.3,true,true),b=many.predict(1.3,true,true);
  for(auto & e:x) {strip(e);}for(auto & e:y) {strip(e);}strip(a);strip(b);EXPECT_EQ(p::Json(x).dump(),p::Json(y).dump());EXPECT_EQ(a.dump(),b.dump());EXPECT_EQ(many.history().size(),14U);
}
TEST(BatchObservation,HarmonicCompleteAugmentedRowsCapsAndVersionMatch)
{
  std::vector<p::Json> a,b;auto sink=[](p::Json){};
  auto capture=[](std::vector<p::Json> & values,const p::ProposalView & v) {values.push_back({{"id",v.leaf},{"samples",v.samples},{"revision",v.revision},{"coefficients",v.coefficients},{"a",v.problem.a},{"b",v.problem.b},{"points",v.points}});};
  p::Axis one(2,history(true),.9,sink,true,true,[&](const p::ProposalView & v){capture(a,v);}),many(2,history(true),.9,sink,true,true,[&](const p::ProposalView & v){capture(b,v);});a.clear();b.clear();
  for(const auto & m:extra(true)) {one.append(m);}many.append_many(extra(true));auto x=one.predict(1.3,true,true),y=many.predict(1.3,true,true);
  strip(x);strip(y);EXPECT_EQ(x.dump(),y.dump());EXPECT_EQ(p::Json(a).dump(),p::Json(b).dump());EXPECT_FALSE(a.empty());
}
TEST(BatchObservation,InvalidMiddleSampleDoesNotModifyAnyHistoryOrPrediction)
{
  p::Axis a(0,history(),.9,[](p::Json){},true,true);auto before=a.predict(.9,true,true);auto input=extra();input[2].epsilon=0.;
  EXPECT_THROW(a.append_many(input),std::invalid_argument);EXPECT_EQ(a.history().size(),10U);auto after=a.predict(.9,true,true);strip(before);strip(after);EXPECT_EQ(before.dump(),after.dump());
}
TEST(BatchObservation,DuplicateAndOutOfOrderRejectedBeforeMutation)
{
  p::Axis a(0,history(),.9,[](p::Json){});auto input=extra();input[2].time=input[1].time;
  EXPECT_THROW(a.append_many(input),std::invalid_argument);
  input=extra();input[0].time=.8;EXPECT_THROW(a.append_many(input),std::invalid_argument);EXPECT_EQ(a.history().size(),10U);
}
TEST(BatchObservation,NonfiniteAndBeyondOriginalDomainRejected)
{
  p::Axis a(0,history(),.9,[](p::Json){});auto input=extra();input.back().value=std::numeric_limits<double>::infinity();
  EXPECT_THROW(a.append_many(input),std::invalid_argument);
  input=extra();input.back().time=30.1;EXPECT_THROW(a.append_many(input),std::invalid_argument);EXPECT_EQ(a.history().size(),10U);
}
TEST(BatchObservation,EmptyBatchDoesNotRefreshCurrentTime)
{
  p::Axis a(0,history(),.9,[](p::Json){});a.append_many({});EXPECT_EQ(a.history().size(),10U);EXPECT_DOUBLE_EQ(a.history().back().time,.9);EXPECT_FALSE(a.predict(2.,false,true)["complete"].get<bool>());
}
TEST(BatchObservation,PartialInitializationStillRejectsWholeBatch)
{
  p::Axis a(0,history(),.9,[](p::Json){},true,true,{},true);EXPECT_THROW(a.append_many(extra()),std::logic_error);EXPECT_EQ(a.history().size(),10U);EXPECT_FALSE(a.initialized());
}
TEST(BatchObservation,OriginalRowBudgetCannotBeBypassed)
{
  p::Axis a(0,history(),.9,[](p::Json){});std::vector<Measurement> input;
  for(int k=0;k<1100;++k) {const double t=1.+k*.001;input.push_back({t,.3+.1*t,.02});}
  EXPECT_THROW(a.append_many(input),std::invalid_argument);EXPECT_EQ(a.history().size(),10U);
}
