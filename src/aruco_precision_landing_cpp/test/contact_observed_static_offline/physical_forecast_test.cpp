// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "physical_forecast.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <limits>
#include <set>
namespace s=aruco_precision_landing_cpp::observed_static_offline;
using J=nlohmann::json;
namespace
{
std::pair<J,s::PhysicalHistories> affine(bool constrained=true)
{
  J input={{"origin",1000.},{"observation_sequence",1},{"axes",J::array()},{"reference_axes",J::array()}};
  s::PhysicalHistories histories;
  for(int axis=0;axis<6;++axis) {
    for(double t:{999.85,999.9,999.95,1000.}) {histories[axis].push_back({t,0.,1.});}
    J spec={{"first",999.85},{"reference",999.85},{"offset",0.},{"amplitude",0.},
      {"frequency",0.},{"radius",0.},{"harmonic",false},{"product_factor",0.},{"scale",{1.,1.}}};
    const J problem={{"columns",2},{"a",constrained?J({1.,0.,-1.,0.,0.,1.,0.,-1.}):J::array()},
      {"b",constrained?J({.1,.1,.001,.001}):J::array()}};
    input["axes"].push_back({{"axis",axis},{"generation",0},{"observed",1000.},{"expected_samples",4},
      {"models",J::array({{{"id",axis},{"axis",axis},{"key",{0,axis,0,0}},{"revision",0},
        {"samples",4},{"observed",1000.},{"spec",spec},{"problem",problem}}})}});
    input["reference_axes"].push_back({{"physical_jerk_cap",0.}});
  }
  return {input,histories};
}
}
TEST(ObservedPhysicalForecast,FullStripPublicationAndLinearTruthAcrossClockEndpoints)
{
  const auto fixture=affine();std::vector<J> records;
  const auto out=s::build_physical_forecast(fixture.first,fixture.second,[&](J r){records.push_back(std::move(r));},[]{});
  ASSERT_TRUE(out.publication.contains("cells"));ASSERT_EQ(out.publication["cells"].size(),200u);
  ASSERT_FALSE(records.empty());EXPECT_EQ(records.front()["record"],"physical_refinement_begin");
  for(const auto & cell:out.publication["cells"]) {
    const double t=cell["end"];const auto & error=cell["axis_error"][0][0];
    // 真函数.1+.001*(t+.15)来自手工固定P的右上角，必须被完整cell包含。
    EXPECT_GE(error[1].get<double>(),.1+.001*(t+.15));
  }
}
TEST(ObservedPhysicalForecast,UnitboxCertificateSurvivesAbsorbingSupportExtraBox)
{
  const auto fixture=affine(false);std::vector<J> records;
  const auto out=s::build_physical_forecast(fixture.first,fixture.second,[&](J r){records.push_back(std::move(r));},[]{});
  ASSERT_TRUE(out.point_bounds.is_array());
  std::size_t queries=0;
  for(const auto & record:records) {if(record["record"]!="physical_bin") {continue;}
    EXPECT_EQ(record["original_rows"],0);EXPECT_EQ(record["rows"],0);
    for(const auto & query:record["queries"]) {
      EXPECT_TRUE(query["rows"].empty());EXPECT_TRUE(query["weights"].empty());
      // linear_upper只证明rounded方向；真实时间端点须同时消费query_pad。
      if(query["derivative"]==0) {EXPECT_GE(query["upper"].get<double>(),1.+.15+query["tau"].get<double>());}
      ++queries;
    }
  }
  EXPECT_EQ(queries,108u);
}
TEST(ObservedPhysicalForecast,InvalidHistoryAndOverfullOriginalMatrixFailBeforeEvidence)
{
  auto fixture=affine();int records=0;auto emit=[&](J){++records;};
  fixture.second[0].back().time=999.99;
  EXPECT_THROW(s::build_physical_forecast(fixture.first,fixture.second,emit,[]{}),std::exception);EXPECT_EQ(records,0);
  fixture=affine();fixture.first["axes"][0]["models"][0]["problem"]["a"]=std::vector<double>(4098,0.);
  fixture.first["axes"][0]["models"][0]["problem"]["b"]=std::vector<double>(2049,1.);
  EXPECT_THROW(s::build_physical_forecast(fixture.first,fixture.second,emit,[]{}),std::exception);EXPECT_EQ(records,0);
}
TEST(ObservedPhysicalForecast,WrongRoundingAndAdmissionFailureCannotPublish)
{
  const auto fixture=affine();int records=0;auto emit=[&](J){++records;};
  ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  EXPECT_THROW(s::build_physical_forecast(fixture.first,fixture.second,emit,[]{}),std::exception);
  ASSERT_EQ(std::fesetround(FE_TONEAREST),0);EXPECT_EQ(records,0);
  EXPECT_THROW(s::build_physical_forecast(fixture.first,fixture.second,emit,[]{throw std::runtime_error("admission");}),std::exception);
}
TEST(ObservedPhysicalForecast,EveryClosedHarmonicBinKeepsOriginalRowsAndActualNonnegativeCertificate)
{
  auto fixture=affine();auto & model=fixture.first["axes"][2]["models"][0];auto & spec=model["spec"];
  spec["harmonic"]=true;spec["amplitude"]=.1;spec["frequency"]=1.;spec["radius"]=.1;
  spec["product_factor"]=.8;spec["scale"]={.1,.01,.1,.1,.0125,.0125,.1};spec["offset"]=.4;
  std::vector<double> matrix,rhs;
  for(int j=0;j<7;++j) {for(int sign:{-1,1}) {for(int k=0;k<7;++k) {matrix.push_back(k==j?sign:0.);}rhs.push_back(1.);}}
  model["problem"]={{"columns",7},{"a",matrix},{"b",rhs}};std::vector<J> records;
  const auto out=s::build_physical_forecast(fixture.first,fixture.second,[&](J r){records.push_back(std::move(r));},[]{});
  std::set<int> base,extra;std::size_t queries=0;
  for(const auto & record:records) {if(record["record"]!="physical_bin"||record["axis"]!=2) {continue;}
    const int count=record["bin_count"],index=record["index"];(count==32?base:extra).insert(index);
    EXPECT_EQ(record["original_rows"],14);EXPECT_EQ(record["rows"],40);
    ASSERT_EQ(record["queries"].size(),count==32?18u:4u);
    for(const auto & query:record["queries"]) {
      EXPECT_EQ(query["rows"].size(),query["weights"].size());
      for(int row:query["rows"].get<std::vector<int>>()) {EXPECT_GE(row,0);EXPECT_LT(row,40);}
      for(double weight:query["weights"].get<std::vector<double>>()) {EXPECT_TRUE(std::isfinite(weight));EXPECT_GT(weight,0.);}
      if(count==64) {EXPECT_EQ(query["derivative"],0);EXPECT_TRUE(query["tau"]==.5||query["tau"]==.55);}
      ++queries;
    }
  }
  EXPECT_EQ(base.size(),32u);EXPECT_EQ(extra.size(),64u);EXPECT_EQ(*base.begin(),0);EXPECT_EQ(*base.rbegin(),31);
  EXPECT_EQ(*extra.begin(),0);EXPECT_EQ(*extra.rbegin(),63);EXPECT_EQ(queries,832u);
  // 对称原P/幅值圆和宽观测保留常函数.4，原32参考不能被额外64位置覆盖改写。
  EXPECT_NEAR(out.strip_mean_pva[2][0].get<double>(),.4,1e-8);
  EXPECT_NEAR(out.strip_mean_pva[2][1].get<double>(),0.,1e-8);EXPECT_NEAR(out.strip_mean_pva[2][2].get<double>(),0.,1e-8);
  EXPECT_EQ(out.publication["cells"].size(),200u);
}
TEST(ObservedPhysicalForecast,WrongGenerationNonfiniteAndExtraRowsOverflowFailBeforeBegin)
{
  auto fixture=affine();int count=0;auto emit=[&](J){++count;};
  fixture.first["axes"][0]["models"][0]["key"][2]=1;
  EXPECT_THROW(s::build_physical_forecast(fixture.first,fixture.second,emit,[]{}),std::exception);EXPECT_EQ(count,0);
  fixture=affine();fixture.second[1][0].value=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(s::build_physical_forecast(fixture.first,fixture.second,emit,[]{}),std::exception);EXPECT_EQ(count,0);
  fixture=affine();auto & model=fixture.first["axes"][0]["models"][0];
  model["spec"]["harmonic"]=true;model["spec"]["amplitude"]=1.;model["spec"]["scale"]={1.,1.,1.,1.,1.,1.,.1};
  model["problem"]={{"columns",7},{"a",std::vector<double>(2030*7,0.)},{"b",std::vector<double>(2030,1.)}};
  EXPECT_THROW(s::build_physical_forecast(fixture.first,fixture.second,emit,[]{}),std::exception);EXPECT_EQ(count,0);
}
