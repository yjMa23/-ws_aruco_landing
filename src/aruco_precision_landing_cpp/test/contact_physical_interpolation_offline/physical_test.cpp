// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "physical.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <future>
#include <sstream>
#include <xmmintrin.h>
namespace p=aruco_precision_landing_cpp::physical_interpolation_offline;
using Json=nlohmann::json;
using I=p::c::I;
namespace
{
Json data(int axis)
{
  return {{"axis",axis},{"observed",1009.65},{"models",Json::array({{{"id",axis},{"axis",axis},{"revision",0},{"observed",1009.65},{"samples",171},{"interval",nullptr},
    {"problem",{{"columns",2},{"a",{1.,0.,-1.,0.,0.,1.,0.,-1.}},{"b",{1.,1.,1.,1.}}}},
    {"spec",{{"first",1000.},{"reference",1009.65},{"offset",5.},{"amplitude",0.},{"frequency",0.},{"radius",0.},{"product_factor",0.},{"harmonic",false},{"scale",{.0001,.0001}}}}}})}};
}
Json reference() {return {{"current_time",1009.65},{"curve",{{"kind","current_state_taylor"},{"reference",1009.65},{"mean_pva",{5.,0.,0.}}}}};}
std::vector<Json> records(const std::string & raw)
{
  namespace j=aruco_precision_landing_cpp::prediction_journal_offline;std::istringstream input(raw);j::read_magic(input);std::string text;std::vector<Json> out;
  while(j::read_record(input,text)) {out.push_back(Json::parse(text));}return out;
}
}
TEST(PhysicalInterpolation,PhysicalCurvatureUsesOriginalAmplitudeAndFrequency)
{
  p::c::Specification s;s.harmonic=true;s.amplitude=.5;const double M=p::physical_curvature(s,{-.7,.8},.03);EXPECT_GE(M,.5*.8*.8+.03);EXPECT_LT(M,.35000000001);
  s.harmonic=false;EXPECT_GE(p::physical_curvature(s,{-3.,3.},.03),.03);EXPECT_LT(p::physical_curvature(s,{-3.,3.},.03),.03000000001);
}
TEST(PhysicalInterpolation,TrueHarmonicCoveredByPhysicalEndpointInterpolation)
{
  p::c::Specification s;s.harmonic=true;s.amplitude=.5;const double a=.155,b=.16,w=.8,M=p::physical_curvature(s,{.7,w},.03);
  for(int sign:{-1,1}) {const auto value=[&](double h){return sign*(.5*std::sin(w*h)-.03*h*h/2.);};const double bound=p::c::maximum(value(a),value(b),M,I(b)-I(a));
    for(int k=0;k<=100;++k) {EXPECT_GE(bound+1e-15,value(a+(b-a)*k/100.));}}
}
TEST(PhysicalInterpolation,InvalidPhysicalPriorAndRoundingRejected)
{
  p::c::Specification s;s.amplitude=-1.;
  EXPECT_THROW(p::physical_curvature(s,{0.,1.},0.),std::invalid_argument);s.amplitude=1.;
  EXPECT_THROW(p::physical_curvature(s,{1.,0.},0.),std::invalid_argument);
  EXPECT_THROW(p::physical_curvature(s,{0.,1.},NAN),std::invalid_argument);const int saved=std::fegetround();std::fesetround(FE_UPWARD);
  EXPECT_THROW(p::physical_curvature(s,{0.,1.},0.),std::invalid_argument);std::fesetround(saved);
}
TEST(PhysicalInterpolation,PrepareRetainsOriginalRowsAndSharedSignedDirections)
{
  const auto axis=p::prepare(data(2),reference(),1009.65,.155,.16);EXPECT_EQ(axis.models[0].problem.b.size(),4U);EXPECT_EQ(axis.models[0].problem.a,data(2)["models"][0]["problem"]["a"].get<std::vector<double>>());
  for(int t=0;t<2;++t) {for(int k=0;k<2;++k) {EXPECT_EQ(axis.queries[0][t][0].q[k],-axis.queries[1][t][0].q[k]);}}
}
TEST(PhysicalInterpolation,BadClockAndFutureInputRejected)
{
  EXPECT_THROW(p::prepare(data(0),reference(),1009.6,.155,.16),std::invalid_argument);
  EXPECT_THROW(p::prepare(data(0),reference(),1009.65,.16,.155),std::invalid_argument);
  auto d=data(0);d["models"][0]["spec"]["reference"]=1010.;
  EXPECT_THROW(p::prepare(d,reference(),1009.65,.155,.16),std::invalid_argument);
}
TEST(PhysicalInterpolation,EverySignedOwnerReturnsTwoCompleteEndpointProofs)
{
  const auto axis=p::prepare(data(2),reference(),1009.65,.155,.16);const auto core=p::d::Clock::now();
  for(int sign:{-1,1}) {const auto r=p::solve(axis,sign,core,core+std::chrono::seconds(2));ASSERT_TRUE(r.complete);EXPECT_GE(r.upper,r.lower);EXPECT_LT(r.upper-r.lower,50e-6);auto log=records(r.journal);EXPECT_EQ(log.front()["record"],"owner_begin");EXPECT_EQ(log.back()["groups"],2);EXPECT_EQ(log.back()["obligations"],2);EXPECT_FALSE(log.back()["adoptable"].get<bool>());EXPECT_LE(r.begin_ms,r.finish_ms);}
}
TEST(PhysicalInterpolation,ParallelAndSerialOwnerTransactionsAreIdentical)
{
  const auto axis=p::prepare(data(2),reference(),1009.65,.155,.16);const auto core=p::d::Clock::now(),deadline=core+std::chrono::seconds(3);std::array<std::future<p::Result>,12> futures;
  for(int k=0;k<12;++k) {futures[k]=std::async(std::launch::async,[&,k]{return p::solve(axis,k%2*2-1,core,deadline);});}
  for(int k=0;k<12;++k) {const auto concurrent=futures[k].get(),serial=p::solve(axis,k%2*2-1,core,deadline);ASSERT_TRUE(concurrent.complete);ASSERT_TRUE(serial.complete);EXPECT_EQ(concurrent.upper,serial.upper);EXPECT_EQ(concurrent.lower,serial.lower);EXPECT_EQ(concurrent.native_calls,serial.native_calls);}
}
TEST(PhysicalInterpolation,OwnerFailureAndDeadlineKeepRejectingPrefix)
{
  auto axis=p::prepare(data(2),reference(),1009.65,.155,.16);const auto core=p::d::Clock::now();auto r=p::solve(axis,-1,core,core);EXPECT_FALSE(r.complete);EXPECT_EQ(records(r.journal).back()["record"],"owner_failure");
  axis.queries[0][1][0].revision=9;r=p::solve(axis,-1,core,core+std::chrono::seconds(1));EXPECT_FALSE(r.complete);const auto log=records(r.journal);EXPECT_EQ(log.back()["group"],1);
}
TEST(PhysicalInterpolation,ThreadFloatingEnvironmentCannotGainQualification)
{
  const auto axis=p::prepare(data(2),reference(),1009.65,.155,.16);const auto core=p::d::Clock::now();const auto saved=_mm_getcsr();_mm_setcsr(saved|0x8000);const auto r=p::solve(axis,-1,core,core+std::chrono::seconds(1));_mm_setcsr(saved);EXPECT_FALSE(r.complete);EXPECT_EQ(records(r.journal).back()["record"],"owner_failure");
}
TEST(PhysicalInterpolation,CombinedJournalStripsOnlyRepeatedMagic)
{
  const auto axis=p::prepare(data(2),reference(),1009.65,.155,.16);const auto core=p::d::Clock::now();const auto a=p::solve(axis,-1,core,core+std::chrono::seconds(1)),b=p::solve(axis,1,core,core+std::chrono::seconds(1));
  ASSERT_TRUE(a.complete&&b.complete);const auto all=records(a.journal+b.journal.substr(8));EXPECT_EQ(all.size(),records(a.journal).size()+records(b.journal).size());
  EXPECT_THROW(records(a.journal+b.journal),std::invalid_argument);
}

TEST(PhysicalInterpolation,ParallelNativeWorkspacesHaveNoSharedMutation)
{
  namespace native=aruco_precision_landing_cpp::native_support_offline;
  const native::Problem problem{2,{1.,.25,-.2,1.,-1.,-.25,.2,-1.},{.3,.4,.35,.45}};
  const std::vector<double> q{.7,-.2};std::array<std::future<native::Result>,12> tasks;
  const auto expected=native::solve(problem,q,false),phase=native::solve(problem,{},true);ASSERT_TRUE(expected.valid);ASSERT_TRUE(phase.valid);
  for(int k=0;k<12;++k) {tasks[k]=std::async(std::launch::async,[&,k]{return native::solve(problem,k%2?std::vector<double>{}:q,k%2);});}
  for(int k=0;k<12;++k) {const auto result=tasks[k].get();const auto & serial=k%2?phase:expected;ASSERT_TRUE(result.valid);EXPECT_EQ(result.status,serial.status);EXPECT_EQ(result.primal,serial.primal);EXPECT_EQ(result.dual,serial.dual);EXPECT_EQ(result.certified_bound,serial.certified_bound);}
}

TEST(PhysicalInterpolation,OriginalFrequencyDomainMustFitEndpointLinearizationRadius)
{
  auto d=data(2);auto & m=d["models"][0];m["spec"]["harmonic"]=true;m["spec"]["amplitude"]=.5;m["spec"]["frequency"]=.8;m["spec"]["radius"]=.1;m["spec"]["scale"]={1.,1.,.5,.5,.1,.1,.1};m["problem"]["columns"]=7;m["interval"]={.6,.9};
  EXPECT_THROW(p::prepare(d,reference(),1009.65,.155,.16),std::invalid_argument);
}
