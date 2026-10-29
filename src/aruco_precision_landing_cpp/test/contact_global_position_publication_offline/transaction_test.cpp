// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "test_input.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <future>
#include <sstream>
namespace g=aruco_precision_landing_cpp::global_position_publication_offline;
using namespace test_input;
TEST(GlobalTransaction,AllOriginalMembersOneGlobalFramePaysFourPositionGroups)
{
  for(bool harmonic:{false,true}) {const auto input=source(harmonic);const auto core=g::Clock::now();auto a=g::prepare(input,owner(),0,core,deadline()),b=g::prepare(input,owner(0,1),1,core,deadline());ASSERT_TRUE(a.ready);ASSERT_TRUE(b.ready);
    const auto r=g::transact(input,0,{&a,&b},core,deadline());ASSERT_TRUE(r.complete)<<r.journal;EXPECT_EQ(r.groups,4);EXPECT_EQ(r.coefficients,harmonic?8:0);EXPECT_EQ(r.leaves.size(),2U);EXPECT_GE(r.finish_ns,r.begin_ns);EXPECT_GT(a.upper_calls+b.upper_calls,0);EXPECT_GT(a.lower_calls+b.lower_calls,0);
    EXPECT_FALSE(g::transact(input,0,{&a,&b},core,deadline()).complete);
  }
}
TEST(GlobalTransaction,FullUnionSucceedsWhenAnOwnerLocalBracketWouldFail)
{
  using namespace g::d;const auto make=[](int id,double cap){return Model{id,0,7,{2,{1.,0.,-1.,0.,0.,1.,0.,-1.},{cap,1.,.5,.5}}};};const std::vector<Model> models{make(0,.6),make(1,.8)};
  const auto oracle=[](int leaf){return Oracle{true,{1.,0.,0.,0.,0.,0.,0.,0.},{{leaf?.8:.5},{0.}}};};Frame local;local.synchronize(1,1.,1.,1.05,{models[0]});const auto first=local.solve(0,{{0,7,{1.,0.},g::I()}},oracle,1.,deadline());EXPECT_FALSE(first.tight);EXPECT_FALSE(local.valid());
  Frame global;global.synchronize(1,1.,1.,1.05,models);const auto result=global.solve(0,{{0,7,{1.,0.},g::I()},{1,7,{1.,0.},g::I()}},oracle,1.,deadline());ASSERT_TRUE(result.tight);EXPECT_EQ(result.proofs.size(),2U);EXPECT_LT(result.upper,.8+1e-12);EXPECT_GT(result.lower,.8-1e-12);
}
TEST(GlobalTransaction,OriginalMappingAndClockFaultsFailBeforeNative)
{
  for(int kind=0;kind<6;++kind) {auto input=source();auto assignment=owner();if(kind==0) {assignment["original_leaf_ids"]={10};}if(kind==1) {assignment["model_ids"]={999};}if(kind==2) {input["axes"][0]["observed"]=1009.;}if(kind==3) {input["axes"][0]["models"][0]["problem"]["a"][0]=INFINITY;}if(kind==4) {input["axes"][0]["models"][0]["spec"]["reference"]=1010.;}
    const auto core=kind==5?g::Clock::now()+std::chrono::seconds(3):g::Clock::now();auto a=g::prepare(input,assignment,0,core,deadline());
    if(kind==3) {auto b=g::prepare(input,owner(0,1),1,core,deadline());EXPECT_FALSE(g::transact(input,0,{&a,&b},core,deadline()).complete);EXPECT_EQ(a.upper_calls+b.upper_calls,0);}else {EXPECT_FALSE(a.ready)<<kind;}EXPECT_EQ(a.native_calls,0);EXPECT_FALSE(a.journal.empty());}
}
TEST(GlobalTransaction,MissingOwnerCannotReduceUnionAndFailureIsLatched)
{
  const auto input=source();const auto core=g::Clock::now();auto a=g::prepare(input,owner(),0,core,deadline()),b=g::prepare(input,owner(0,1),1,core,deadline());EXPECT_FALSE(g::transact(input,0,{&a},core,deadline()).complete);EXPECT_FALSE(g::transact(input,0,{&a,&b},core,deadline()).complete);
}
TEST(GlobalTransaction,SameIdButChangedPVersionPhysicalSpecOrFrequencyCannotBind)
{
  for(int kind=0;kind<5;++kind) {auto input=source(true);const auto core=g::Clock::now();auto a=g::prepare(input,owner(),0,core,deadline()),b=g::prepare(input,owner(0,1),1,core,deadline());ASSERT_TRUE(a.ready);ASSERT_TRUE(b.ready);
    auto & m=input["axes"][0]["models"][0];if(kind==0) {m["revision"]=10;}if(kind==1) {m["problem"]["b"][0]=.1;}if(kind==2) {m["spec"]["amplitude"]=.001;}if(kind==3) {m["interval"]={.9,1.1};}if(kind==4) {input["reference_axes"][0]["curve"]["mean_pva"]={0.,1.,0.};}
    EXPECT_FALSE(g::transact(input,0,{&a,&b},core,deadline()).complete)<<kind;EXPECT_EQ(a.upper_calls+b.upper_calls,0);}
}
TEST(GlobalTransaction,ExpiredGlobalTransactionRetainsAllAlreadyPreparedOwners)
{
  const auto input=source();const auto core=g::Clock::now();auto a=g::prepare(input,owner(),0,core,deadline()),b=g::prepare(input,owner(0,1),1,core,deadline());const auto r=g::transact(input,0,{&a,&b},core,core);EXPECT_FALSE(r.complete);EXPECT_EQ(a.upper_calls+b.upper_calls,0);EXPECT_FALSE(r.journal.empty());EXPECT_GE(r.finish_ns,r.begin_ns);
}
TEST(GlobalTransaction,InputStorageIsNotBorrowedAndArchivedErrorsDoNotEnter)
{
  auto input=source();const auto copy=input;const auto core=g::Clock::now();auto a=g::prepare(input,owner(),0,core,deadline()),b=g::prepare(input,owner(0,1),1,core,deadline());input.clear();auto changed=copy;changed["reference_axes"][0]["current_lower"]={-999.,-999.,-999.};changed["reference_axes"][0]["current_upper"]={999.,999.,999.};
  const auto r=g::transact(changed,0,{&a,&b},core,deadline());ASSERT_TRUE(r.complete)<<r.journal;EXPECT_LT(r.leaves[0].upper[0][1],.01);
}
TEST(GlobalTransaction,IndependentAxesDoNotHideBadAxisAndAllFuturesAreCollected)
{
  auto input=source(false,1);input["axes"][0]["models"][0]["spec"]["reference"]=1010.;const auto core=g::Clock::now();std::array<g::Owner,6> owners;
  for(int axis=0;axis<6;++axis) {owners[axis]=g::prepare(input,owner(axis,0,1),axis,core,deadline());}
  std::array<std::future<g::AxisResult>,6> futures;for(int axis=0;axis<6;++axis) {futures[axis]=std::async(std::launch::async,[&,axis]{return g::transact(input,axis,{&owners[axis]},core,deadline());});}
  for(int axis=0;axis<6;++axis) {const auto r=futures[axis].get();EXPECT_EQ(r.complete,axis!=0)<<axis;EXPECT_FALSE(r.journal.empty());}
}
TEST(GlobalTransaction,LiveJournalCannotOverwritePreviousEvidence)
{
  const auto core=g::Clock::now();const auto folder=std::filesystem::temp_directory_path()/("aruco_global_unit_"+std::to_string(core.time_since_epoch().count()));std::filesystem::create_directory(folder);const auto path=folder/"owner.cpj";const auto r=g::prepare(source(),owner(),0,core,core,path.string());EXPECT_FALSE(r.ready);const auto size=std::filesystem::file_size(path);EXPECT_GT(size,8U);
  EXPECT_ANY_THROW(g::prepare(source(),owner(),0,core,deadline(),path.string()));EXPECT_EQ(std::filesystem::file_size(path),size);
}
TEST(GlobalTransaction,ExistingCurrentTransactionsKeepOwnerLocalOrderAndPhysicalRows)
{
  auto input=source();
  input["axes"][0]["models"][1]["problem"]["b"]={1./512.,1./512.,1./512.,1./512.};
  std::vector<std::unique_ptr<aruco_precision_landing_cpp::query_slot_offline::Support>> supports;
  for(int leaf=0;leaf<2;++leaf) {auto & p=input["axes"][0]["models"][leaf]["problem"];g::d::Problem physical{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()};
    supports.push_back(std::make_unique<aruco_precision_landing_cpp::query_slot_offline::Support>(physical));const auto & full=supports.back()->augmented_problem();p={{"columns",full.columns},{"a",full.a},{"b",full.b}};}
  auto assignment=owner(0,0,1);assignment["model_ids"]={1,0};assignment["original_leaf_ids"]={10,9};int calls=0;
  const auto core=g::Clock::now();auto a=g::prepare(input,assignment,0,core,deadline(),{}, {},[&](int local,const std::vector<double> & q) {
    ++calls;auto & support=*supports.at(1-local);auto raw=support.support(0,q);return g::d::ExistingUpper{raw,support.numeric_point(0),4,4};});
  ASSERT_TRUE(a.ready);const auto r=g::transact(input,0,{&a},core,deadline());ASSERT_TRUE(r.complete)<<r.journal;EXPECT_EQ(calls,a.upper_calls);EXPECT_GT(calls,0);
  namespace j=aruco_precision_landing_cpp::prediction_journal_offline;std::istringstream stream(r.journal);j::read_magic(stream);std::string record;int uppers=0;
  while(j::read_record(stream,record)) {const auto value=g::Json::parse(record);if(value.at("record")=="upper") {EXPECT_EQ(value.at("initial_rows"),4);EXPECT_EQ(value.at("physical_rows"),4);++uppers;}}
  EXPECT_EQ(uppers,calls);
}
TEST(GlobalTransaction,ExistingPhysicalRowMismatchRetainsFailureWithoutColdFallback)
{
  const auto input=source(false,1);const auto core=g::Clock::now();int calls=0;
  auto a=g::prepare(input,owner(0,0,1),0,core,deadline(),{}, {},[&](int,const std::vector<double> &) {++calls;g::d::ExistingUpper out;out.physical_rows=1;return out;});
  ASSERT_TRUE(a.ready);const auto r=g::transact(input,0,{&a},core,deadline());EXPECT_FALSE(r.complete);EXPECT_EQ(calls,1);EXPECT_EQ(a.native_calls,0);EXPECT_NE(r.journal.find("EXISTING_ROW_IDENTITY"),std::string::npos);
}
TEST(GlobalTransaction,ChangedVersionIsRejectedBeforeExistingCurrentQuery)
{
  auto input=source(false,1);const auto core=g::Clock::now();int calls=0;
  auto a=g::prepare(input,owner(0,0,1),0,core,deadline(),{}, {},[&](int,const std::vector<double> &) {++calls;return g::d::ExistingUpper{};});ASSERT_TRUE(a.ready);
  input["axes"][0]["models"][0]["revision"]=10;EXPECT_FALSE(g::transact(input,0,{&a},core,deadline()).complete);EXPECT_EQ(calls,0);
}
