// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "provider.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <gtest/gtest.h>
#include <fstream>
#include <sstream>
namespace p=aruco_precision_landing_cpp::purified_transaction_offline;
namespace f=aruco_precision_landing_cpp::physical_interpolation_offline;
namespace d=aruco_precision_landing_cpp::demand_witness_offline;
using Json=nlohmann::json;
namespace
{
d::Model model() {return {42,2,7,{2,{1.,0.,-1.,0.,0.,1.,0.,-1.,1.,1.,-1.,-1.},{.1,1.,.1,1.,.2,2.}}};}
d::Upper actual_role()
{
  d::Upper u;u.oracle.admitted=true;u.full_backend_certificate=true;u.reason="CURRENT_NONNEGATIVE_UPPER";u.numeric={0.,0.};u.raw.fallback.backend_attempted=true;auto & n=u.raw.fallback.backend;n.valid=true;n.status=0;n.iterations=3;n.dual={.9,.01,.9,.01,.11,.1};n.certified_bound=aruco_precision_landing_cpp::native_support_offline::certify(model().problem,n.dual,{.9,.9},false);
  u.oracle.weights=n.dual;u.oracle.weights.resize(10,0.);u.raw.certificate.bound=1.8;return u;
}
d::Clock::time_point deadline() {return d::Clock::now()+std::chrono::seconds(2);}
f::Axis axis()
{
  Json spec={{"first",1000.},{"reference",1009.65},{"offset",5.},{"amplitude",0.},{"frequency",0.},{"radius",0.},{"product_factor",0.},{"harmonic",false},{"scale",{.0001,.0001}}};
  Json m={{"id",0},{"axis",2},{"revision",0},{"observed",1009.65},{"samples",171},{"interval",nullptr},{"spec",spec},{"problem",{{"columns",2},{"a",{1.,0.,-1.,0.,0.,1.,0.,-1.}},{"b",{1.,1.,1.,1.}}}}};
  return f::prepare({{"axis",2},{"observed",1009.65},{"models",Json::array({m})}},{{"current_time",1009.65},{"curve",{{"kind","current_state_taylor"},{"reference",1009.65},{"mean_pva",{5.,0.,0.}}}}},1009.65,.155,.16);
}
std::vector<Json> records(const std::string & data)
{
  namespace j=aruco_precision_landing_cpp::prediction_journal_offline;std::istringstream input(data);j::read_magic(input);std::string value;std::vector<Json> out;while(j::read_record(input,value)) {out.push_back(Json::parse(value));}return out;
}
}
TEST(PurifiedTransaction,SelectedCertificateKeepsRawAndNumericProposal)
{
  auto u=actual_role();const auto dual=u.raw.fallback.backend.dual,numeric=u.numeric;const auto info=p::transform(model(),{.9,.9},u,deadline());ASSERT_TRUE(info.at("attempted"));ASSERT_TRUE(info.at("selected"));EXPECT_TRUE(u.full_backend_certificate);EXPECT_EQ(u.raw.fallback.backend.dual,dual);EXPECT_EQ(u.numeric,numeric);EXPECT_EQ(u.reason,"CURRENT_NONNEGATIVE_UPPER");EXPECT_LE(std::count_if(u.oracle.weights.begin(),u.oracle.weights.end(),[](double w){return w>0.;}),2);EXPECT_EQ(info.at("revision"),7);
}
TEST(PurifiedTransaction,PhysicalNativeDualUsesStableBoxOrderAndKeepsRaw)
{
  auto m=model();auto u=actual_role();u.initial_rows=2;u.physical_rows=6;
  m.problem.a.insert(m.problem.a.begin()+4,{1.,0.,-1.,0.,0.,1.,0.,-1.});
  m.problem.b.insert(m.problem.b.begin()+2,4,1.);
  u.oracle.weights={.9,.01,0.,0.,0.,0.,.9,.01,.11,.1,0.,0.,0.,0.};
  const auto raw=u.raw.fallback.backend.dual,old=u.oracle.weights;
  const auto info=p::transform(m,{.9,.9},u,deadline());ASSERT_TRUE(info.at("selected"))<<info;
  EXPECT_EQ(u.raw.fallback.backend.dual,raw);EXPECT_EQ(u.oracle.weights.size(),14U);
  EXPECT_LT(info.at("upper").get<double>(),.181);EXPECT_NE(u.oracle.weights,old);
  for(int row=2;row<6;++row) {EXPECT_EQ(u.oracle.weights[row],0.);}
}
TEST(PurifiedTransaction,InvalidPhysicalDualMetadataKeepsOriginalCertificate)
{
  auto m=model();auto u=actual_role();m.problem.a.insert(m.problem.a.begin()+4,{1.,0.,-1.,0.,0.,1.,0.,-1.});m.problem.b.insert(m.problem.b.begin()+2,4,1.);
  u.initial_rows=7;u.physical_rows=6;const auto raw=u.raw.fallback.backend.dual,weights=u.oracle.weights;
  const auto info=p::transform(m,{.9,.9},u,deadline());EXPECT_FALSE(info.at("selected"));EXPECT_EQ(info.at("reason"),"INPUT_SHAPE_FINITE");EXPECT_EQ(u.raw.fallback.backend.dual,raw);EXPECT_EQ(u.oracle.weights,weights);
}
TEST(PurifiedTransaction,NoCurrentNativeSelectionMeansNoPurifierCall)
{
  auto u=actual_role();u.full_backend_certificate=false;const auto weights=u.oracle.weights;const auto info=p::transform(model(),{.9,.9},u,deadline());EXPECT_FALSE(info.at("attempted"));EXPECT_FALSE(info.at("selected"));EXPECT_TRUE(info.at("kernel_s").is_null());EXPECT_EQ(u.oracle.weights,weights);
}
TEST(PurifiedTransaction,OriginalBackendFailureCannotBecomeAdmitted)
{
  auto u=actual_role();u.oracle.admitted=false;u.reason="ORIGINAL_BACKEND_FAILURE";const auto info=p::transform(model(),{.9,.9},u,deadline());EXPECT_FALSE(info.at("attempted"));EXPECT_FALSE(u.oracle.admitted);EXPECT_EQ(u.reason,"ORIGINAL_BACKEND_FAILURE");
}
TEST(PurifiedTransaction,NegativeDualKeepsOriginalOracleWithoutClipping)
{
  auto u=actual_role();u.raw.fallback.backend.dual[0]=-1e-30;const auto weights=u.oracle.weights;const auto info=p::transform(model(),{.9,.9},u,deadline());EXPECT_TRUE(info.at("attempted"));EXPECT_FALSE(info.at("selected"));EXPECT_EQ(info.at("reason"),"NEGATIVE_INPUT_DUAL");EXPECT_EQ(u.oracle.weights,weights);EXPECT_EQ(u.raw.fallback.backend.dual[0],-1e-30);
}
TEST(PurifiedTransaction,TimeoutAndBadDirectionCannotYieldNewOracle)
{
  auto u=actual_role();const auto weights=u.oracle.weights;const auto info=p::transform(model(),{.9,.9},u,d::Clock::now());EXPECT_FALSE(info.at("selected"));EXPECT_EQ(info.at("reason"),"DEADLINE");EXPECT_EQ(u.oracle.weights,weights);
  const auto bad=p::transform(model(),{NAN,.9},u,deadline());EXPECT_FALSE(bad.at("selected"));EXPECT_EQ(u.oracle.weights,weights);
}
TEST(PurifiedTransaction,DefaultOwnerKeepsOriginalSchemaAndAnalyticBound)
{
  const auto a=axis();const auto core=d::Clock::now();const auto result=f::solve(a,1,core,deadline());ASSERT_TRUE(result.complete);EXPECT_GE(result.upper,.0001160002);EXPECT_LT(result.upper,.000116001);int count=0;
  for(const auto & r:records(result.journal)) {if(r.at("record")=="upper") {EXPECT_FALSE(r.contains("provider"));++count;}}EXPECT_GT(count,0);
}
TEST(PurifiedTransaction,ExplicitProviderIsPaidAndRecordedAfterRealUpper)
{
  const auto a=axis();const auto core=d::Clock::now();int calls=0;const auto result=f::solve(a,-1,core,deadline(),[&](int leaf,const std::vector<double> & q,d::Upper & u,d::Clock::time_point time) {++calls;EXPECT_TRUE(u.oracle.admitted);return p::transform(a.models.at(leaf),q,u,time);});
  ASSERT_TRUE(result.complete);EXPECT_EQ(calls,result.upper_calls);for(const auto & r:records(result.journal)) {if(r.at("record")=="upper") {EXPECT_EQ(r.at("provider").at("kind"),"CURRENT_NATIVE_PURIFICATION");}}
}
TEST(PurifiedTransaction,ProviderExceptionRejectsOwnerAndRetainsFailure)
{
  const auto a=axis();const auto core=d::Clock::now();const auto result=f::solve(a,1,core,deadline(),[](int,const std::vector<double> &,d::Upper &,d::Clock::time_point)->Json {throw std::runtime_error("synthetic provider failure");});
  EXPECT_FALSE(result.complete);EXPECT_GT(result.upper_calls,0);EXPECT_EQ(records(result.journal).back().at("record"),"owner_failure");EXPECT_EQ(records(result.journal).back().at("reason"),"synthetic provider failure");
}
TEST(PurifiedTransaction,WrongVersionFailsBeforeTransform)
{
  auto a=axis();a.queries[1][0][0].revision=9;const auto core=d::Clock::now();int calls=0;const auto result=f::solve(a,1,core,deadline(),[&](int,const std::vector<double> &,d::Upper &,d::Clock::time_point) {++calls;return Json{};});EXPECT_FALSE(result.complete);EXPECT_EQ(calls,0);
}
TEST(PurifiedTransaction,RealNativeWorkspacePrecedesTransformation)
{
  std::ifstream file(BACKEND_MATRIX_FIXTURE);ASSERT_TRUE(file.good());d::Problem problem;int rows;file>>problem.columns>>rows;problem.a.resize(rows*problem.columns);problem.b.resize(rows);std::vector<double> q(problem.columns),next(problem.columns);for(auto * v:{&problem.a,&problem.b,&q,&next}) {for(auto & x:*v) {file>>x;}}ASSERT_FALSE(file.fail());
  const d::Model m{0,2,0,problem};d::Backend backend({m});auto u=backend.upper(0,q,deadline());ASSERT_TRUE(u.oracle.admitted)<<u.reason;ASSERT_TRUE(u.raw.fallback.backend_attempted);const auto raw=u.raw.fallback.backend.dual,numeric=u.numeric;const auto info=p::transform(m,q,u,deadline());EXPECT_EQ(info.at("attempted"),u.full_backend_certificate);EXPECT_EQ(u.raw.fallback.backend.dual,raw);EXPECT_EQ(u.numeric,numeric);if(info.at("selected").get<bool>()) {EXPECT_LE(std::count_if(u.oracle.weights.begin(),u.oracle.weights.end(),[](double w){return w>0.;}),problem.columns);}
}
