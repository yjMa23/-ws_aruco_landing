// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transaction.hpp"
#include <gtest/gtest.h>
#include <xmmintrin.h>
#include <filesystem>
#include <fstream>
namespace d=aruco_precision_landing_cpp::demand_publication_offline;
namespace
{
std::vector<d::Leaf> leaves(double radius=.001)
{
  std::vector<d::Leaf> out;for(int axis=0;axis<6;++axis) {d::Leaf leaf;leaf.id=axis;leaf.axis=axis;for(auto & endpoint:leaf.upper) {for(auto & derivative:endpoint) {derivative={radius,radius};}}out.push_back(leaf);}return out;
}
d::Json source(bool harmonic=false)
{
  d::Json axes=d::Json::array(),refs=d::Json::array();for(int axis=0;axis<6;++axis) {const int n=harmonic?7:2;std::vector<double> a(2*n*n,0.),b(2*n,1./1024.);for(int k=0;k<n;++k) {a[2*k*n+k]=1.;a[(2*k+1)*n+k]=-1.;}
    d::Json spec={{"first",1000.},{"reference",1009.65},{"offset",0.},{"amplitude",harmonic?.01:0.},{"frequency",harmonic?1.:0.},{"radius",harmonic?1e-6:0.},{"product_factor",1.},{"harmonic",harmonic},{"scale",std::vector<double>(n,1.)}};
    d::Json m={{"id",axis},{"axis",axis},{"revision",9},{"observed",1009.65},{"samples",171},{"key",{0,axis,0,9}},{"interval",harmonic?d::Json({1.,1.}):d::Json({0.,0.})},{"problem",{{"columns",n},{"a",a},{"b",b}}},{"spec",spec}};
    axes.push_back({{"axis",axis},{"observed",1009.65},{"models",{m}}});refs.push_back({{"current_time",1009.65},{"curve",{{"kind","current_state_taylor"},{"mean_pva",{0.,0.,0.}}}}});}
  return {{"origin",1009.65},{"axes",axes},{"reference_axes",refs}};
}
d::Json owner() {return {{"axis",0},{"owner",0},{"count",1},{"model_ids",{0}},{"original_leaf_ids",{9}}};}
auto end() {return d::p::d::Clock::now()+std::chrono::seconds(1);}
}
TEST(DemandEnvelope,Original200CellsAndFreshErrorsUseNoArchivedBounds)
{
  const auto out=d::envelope(leaves(),d::Mean{},1009.65);ASSERT_EQ(out["cells"].size(),200U);EXPECT_GE(out["longest_ideal_run_s"].get<double>(),.16);EXPECT_EQ(out["H_s"],0);EXPECT_TRUE(out["not_reachable_window"].get<bool>());
  EXPECT_EQ(out["cells"][31]["end"],.16);EXPECT_EQ(out["cells"][199]["end"],1.);EXPECT_GT(out["cells"][100]["axis_error"][0][0][1].get<double>(),.001);
}
TEST(DemandEnvelope,WholeSpanIntersectedOnlyInsideFirst32Cells)
{
  auto values=leaves(.01);for(auto & leaf:values) {leaf.upper[1][0]={-.009,-.009};leaf.curvature[0]=0.;}
  EXPECT_THROW(d::envelope(values,d::Mean{},1009.65),std::invalid_argument);
  values=leaves(.01);for(auto & leaf:values) {leaf.upper[1][0]={.00001,.00001};}
  const auto out=d::envelope(values,d::Mean{},1009.65);EXPECT_GE(out["cells"][0]["axis_error"][0][0][1].get<double>(),.01);EXPECT_GT(out["cells"][32]["axis_error"][0][0][1].get<double>(),.01);
}
TEST(DemandEnvelope,ConditionalLeavesAreUnionedAfterIntersection)
{
  auto values=leaves();auto another=values[0];another.id=100;for(auto & endpoint:another.upper) {endpoint[0]={.002,.003};}values.push_back(another);const auto out=d::envelope(values,d::Mean{},1009.65);
  EXPECT_LE(out["cells"][0]["axis_error"][0][0][0].get<double>(),-.002);EXPECT_GE(out["cells"][0]["axis_error"][0][0][1].get<double>(),.003);
}
TEST(DemandEnvelope,PhysicalDerivativeCurvaturesPreserveAmplitudeFrequencyAndReference)
{
  d::p::c::Specification s;s.harmonic=true;s.amplitude=.2;s.scale=std::vector<double>(7,1.);const auto M=d::curvature(s,{-2.,1.},{0.,0.,.1});EXPECT_GE(M[0],.9);EXPECT_GE(M[1],1.6);EXPECT_GE(M[2],3.2);
  s.harmonic=false;s.scale={1.,1.};const auto linear=d::curvature(s,{0.,0.},{0.,0.,.1});EXPECT_GE(linear[0],.1);EXPECT_EQ(linear[1],0.);EXPECT_EQ(linear[2],0.);
}
TEST(DemandEnvelope,MissingAxisDuplicateLeafBadIntervalsAndNonfiniteFail)
{
  auto values=leaves();values.pop_back();EXPECT_THROW(d::envelope(values,d::Mean{},1009.65),std::invalid_argument);
  values=leaves();values.push_back(values[0]);EXPECT_THROW(d::envelope(values,d::Mean{},1009.65),std::invalid_argument);
  for(int kind=0;kind<4;++kind) {values=leaves();if(kind==0) {values[0].jerk=-1.;}if(kind==1) {values[0].curvature[1]=NAN;}if(kind==2) {values[0].upper[0][0]={-2.,-2.};}if(kind==3) {values[0].axis=6;}
    EXPECT_THROW(d::envelope(values,d::Mean{},1009.65),std::invalid_argument);}
}
TEST(DemandEnvelope,StaleOriginalTaskAndFloatingPointFailuresCannotCreateGoodCells)
{
  const auto out=d::envelope(leaves(),d::Mean{},1031.);EXPECT_EQ(out["ideal_inside_cells"],0);const auto old=_mm_getcsr();_mm_setcsr(old|0x8040);EXPECT_THROW(d::envelope(leaves(),d::Mean{},1009.65),std::invalid_argument);_mm_setcsr(old);
}
TEST(DemandTransaction,RealColdSyntheticLinearBusinessHasAnalyticZerosAndNoCoefficientNative)
{
  const auto core=d::p::d::Clock::now();const auto result=d::transact(source(),owner(),core,end());ASSERT_TRUE(result.complete)<<result.journal;EXPECT_EQ(result.groups,8);EXPECT_EQ(result.coefficients,0);EXPECT_EQ(result.leaves.size(),1U);EXPECT_GE(result.finish_ms,result.begin_ms);EXPECT_GT(result.upper_calls,0);
}
TEST(DemandTransaction,RealColdSyntheticHarmonicBusinessPaysAllFourProposals)
{
  const auto core=d::p::d::Clock::now();const auto result=d::transact(source(true),owner(),core,end());ASSERT_TRUE(result.complete)<<result.journal;EXPECT_EQ(result.groups,12);EXPECT_EQ(result.coefficients,4);EXPECT_EQ(result.leaves.size(),1U);
}
TEST(DemandTransaction,ChangedArchivedErrorsCannotLeakIntoProducerOwner)
{
  auto input=source();input["reference_axes"][0]["current_lower"]={-999.,-999.,-999.};input["reference_axes"][0]["current_upper"]={999.,999.,999.};const auto core=d::p::d::Clock::now();const auto result=d::transact(input,owner(),core,end());ASSERT_TRUE(result.complete);EXPECT_LT(result.leaves[0].upper[0][0][1],.01);
}
TEST(DemandTransaction,WrongIdentityNonfiniteProblemAndDeadlineRetainFailure)
{
  auto bad=owner();bad["original_leaf_ids"]={10};auto core=d::p::d::Clock::now();EXPECT_FALSE(d::transact(source(),bad,core,end()).complete);
  auto input=source();input["axes"][0]["models"][0]["problem"]["a"][0]=INFINITY;core=d::p::d::Clock::now();EXPECT_FALSE(d::transact(input,owner(),core,end()).complete);
  core=d::p::d::Clock::now();const auto result=d::transact(source(),owner(),core,core);EXPECT_FALSE(result.complete);EXPECT_FALSE(result.journal.empty());
}

TEST(DemandTransaction,InvalidZeroRadiusSyntheticSpecificationFailsBeforeNative)
{
  auto input=source(true);input["axes"][0]["models"][0]["spec"]["radius"]=0.;const auto core=d::p::d::Clock::now();const auto result=d::transact(input,owner(),core,end());EXPECT_FALSE(result.complete);EXPECT_EQ(result.native_calls,0);
}
TEST(DemandTransaction,LiveProofFileRetainsFailureAndCannotOverwriteEvidence)
{
  const auto core=d::p::d::Clock::now();const auto folder=std::filesystem::temp_directory_path()/("aruco_demand_unit_"+std::to_string(core.time_since_epoch().count()));std::filesystem::create_directory(folder);const auto path=folder/"owner.cpj";
  const auto result=d::transact(source(),owner(),core,core,path.string());EXPECT_FALSE(result.complete);std::ifstream input(path,std::ios::binary);std::string raw((std::istreambuf_iterator<char>(input)),std::istreambuf_iterator<char>());EXPECT_GT(raw.size(),8U);EXPECT_EQ(raw.substr(0,8),"CPJCB001");
  EXPECT_THROW(d::transact(source(),owner(),core,end(),path.string()),std::runtime_error);
  EXPECT_EQ(std::filesystem::file_size(path),raw.size());
}

TEST(DemandTransaction,WrongObservationFutureReferenceAndClockReversalFailClosed)
{
  auto input=source();input["axes"][0]["observed"]=1009.;auto core=d::p::d::Clock::now();EXPECT_FALSE(d::transact(input,owner(),core,end()).complete);
  input=source();input["axes"][0]["models"][0]["observed"]=1009.;core=d::p::d::Clock::now();EXPECT_FALSE(d::transact(input,owner(),core,end()).complete);
  input=source();input["axes"][0]["models"][0]["spec"]["reference"]=1010.;core=d::p::d::Clock::now();EXPECT_FALSE(d::transact(input,owner(),core,end()).complete);
  core=d::p::d::Clock::now()+std::chrono::seconds(2);EXPECT_FALSE(d::transact(source(),owner(),core,core+std::chrono::seconds(1)).complete);
}
