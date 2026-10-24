// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_row_cone_offline/kernel.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <gtest/gtest.h>
#include <sstream>
#include <cmath>
namespace r=aruco_precision_landing_cpp::row_cone_offline;
namespace j=aruco_precision_landing_cpp::prediction_journal_offline;
namespace
{
r::Result example(bool deferred)
{
  std::vector<r::Model> models;std::vector<r::Query> queries;
  for(int id=0;id<50;++id) {models.push_back({id,2,0,{2,{1.,0.,1.,0.,0.,1.,0.,-1.},{id==49?1.:.1,id==49?.6:.5,1.,1.}}});queries.push_back({id,0,{1.,0.},r::Interval()});}
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,models);
  return frame.solve(0,queries,[](int leaf) {r::Oracle out;out.admitted=true;out.weights.assign(8,0.);out.weights[leaf==49?1:0]=1.;return out;},10.,r::Clock::now()+std::chrono::seconds(1),[](int leaf) {return std::vector<r::Interval>{r::Interval(leaf==49?.6:.1),r::Interval()};},deferred);
}
j::Json decoded(const std::string & bytes)
{
  std::istringstream input(bytes);j::read_magic(input);std::string text;if(!j::read_record(input,text)) {throw std::runtime_error("missing record");}return j::Json::parse(text);
}
}
TEST(DeferredSupport,ValidDominatedCertificatesAvoidNewFamilyWork)
{
  const auto eager=example(false),lazy=example(true);ASSERT_TRUE(eager.tight);ASSERT_TRUE(lazy.tight);EXPECT_EQ(lazy.proofs.size(),50);EXPECT_LE(lazy.upper-lazy.lower,1e-9);EXPECT_LT(lazy.trials,eager.trials);EXPECT_LT(lazy.factorizations,eager.factorizations);
  for(const auto & p:lazy.proofs) {EXPECT_LE(p.upper,lazy.upper);EXPECT_GE(p.upper,p.leaf==49?.6:.1);EXPECT_EQ(p.residual.size(),2);}
}
TEST(DeferredSupport,ExpiredClockAndWrongVersionCannotDiscover)
{
  r::Frame frame;const std::vector<r::Model> models={{0,2,0,{2,{1.,0.,0.,1.},{1.,1.}}}};frame.synchronize(1,10.,10.,10.05,models);int calls=0;const auto oracle=[&](int) {++calls;return r::Oracle{};};
  EXPECT_THROW(frame.solve(0,{{0,0,{1.,0.},r::Interval()}},oracle,10.,r::Clock::now(),{},true),std::runtime_error);EXPECT_EQ(calls,0);EXPECT_FALSE(frame.valid());
  frame.synchronize(2,10.01,10.01,10.06,models);
  EXPECT_THROW(frame.solve(0,{{0,1,{1.,0.},r::Interval()}},oracle,10.01,r::Clock::now()+std::chrono::seconds(1),{},true),std::runtime_error);EXPECT_EQ(calls,0);
}
TEST(DeferredSupport,FailedOracleDoesNotQualify)
{
  r::Frame frame;frame.synchronize(1,10.,10.,10.05,{{0,2,0,{2,{1.,0.,0.,1.},{1.,1.}}}});
  EXPECT_THROW(frame.solve(0,{{0,0,{1.,0.},r::Interval()}},[](int) {return r::Oracle{};},10.,r::Clock::now()+std::chrono::seconds(1),{},true),std::runtime_error);EXPECT_FALSE(frame.valid());
}
TEST(DeferredSupport,NegativeOracleAndStaleCallAreRejected)
{
  r::Frame frame;const std::vector<r::Model> models={{0,2,0,{2,{1.,0.,0.,1.},{1.,1.}}}};frame.synchronize(1,10.,10.,10.05,models);
  EXPECT_THROW(frame.solve(0,{{0,0,{1.,0.},r::Interval()}},[](int) {return r::Oracle{true,{-1e-30,0.,0.,0.,0.,0.},{r::Interval(),r::Interval()}};},10.,r::Clock::now()+std::chrono::seconds(1),{},true),std::runtime_error);EXPECT_FALSE(frame.valid());
  frame.synchronize(2,10.01,10.01,10.06,models);
  EXPECT_THROW(frame.solve(0,{{0,0,{1.,0.},r::Interval()}},[](int) {return r::Oracle{};},10.07,r::Clock::now()+std::chrono::seconds(1),{},true),std::runtime_error);
}
TEST(SparseWeights,OnlyPositiveFloatZeroIsOmitted)
{
  std::ostringstream output;j::Writer writer(output,true,true);writer.write({{"record","upper"},{"weights",j::Json::array({0.,-0.,0,1.,nullptr,-1e-300})}});const auto w=decoded(output.str()).at("weights");EXPECT_EQ(w.at("encoding"),"sparse_f64_v1");EXPECT_EQ(w.at("length"),6);EXPECT_EQ(w.at("indices"),j::Json({1,2,3,4,5}));EXPECT_TRUE(std::signbit(w.at("values").at(0).get<double>()));EXPECT_TRUE(w.at("values").at(1).is_number_integer());EXPECT_TRUE(w.at("values").at(3).is_null());
}
TEST(SparseWeights,GroupVisitsAndEmptyLowerWeightsRetainShape)
{
  std::ostringstream output;j::Writer writer(output,true,true);writer.write({{"record","group"},{"visits",j::Json::array({{{"weights",{0.,1.}}}})},{"lower_requests",j::Json::array({{{"weights",j::Json::array()}}})}});const auto r=decoded(output.str());EXPECT_EQ(r.at("visits").at(0).at("weights").at("indices"),j::Json({1}));EXPECT_EQ(r.at("lower_requests").at(0).at("weights").at("length"),0);
}
TEST(SparseWeights,NonfiniteRetainedAsOriginalCanonicalNull)
{
  std::ostringstream output;j::Writer writer(output,true,true);writer.write({{"record","upper"},{"weights",{NAN,INFINITY,0.}}});const auto w=decoded(output.str()).at("weights");EXPECT_EQ(w.at("indices"),j::Json({0,1}));EXPECT_TRUE(w.at("values").at(0).is_null());EXPECT_TRUE(w.at("values").at(1).is_null());
}
TEST(SparseWeights,UnsupportedShapeAndUnframedFailBeforeRecord)
{
  std::ostringstream output;
  EXPECT_THROW(j::Writer(output,false,true),std::invalid_argument);EXPECT_TRUE(output.str().empty());j::Writer writer(output,true,true);
  EXPECT_THROW(writer.write({{"record","upper"},{"weights",1}}),std::invalid_argument);EXPECT_EQ(output.str(),"CPJCB001");
}
TEST(SparseWeights,DefaultKeepsDenseArrayAndIoFailureThrows)
{
  std::ostringstream output;j::Writer writer(output,true);writer.write({{"record","upper"},{"weights",{0.,1.}}});EXPECT_TRUE(decoded(output.str()).at("weights").is_array());std::ostringstream bad;bad.setstate(std::ios::badbit);
  EXPECT_THROW(j::Writer(bad,true,true),std::runtime_error);
}
TEST(SparseWeights,ExpandedSchemaStillEnforcesDepthAndDimensionBeforeOutput)
{
  std::ostringstream output;j::Writer writer(output,true,true);j::Json nested=1.;for(int k=0;k<63;++k) {nested=j::Json::array({nested});}
  EXPECT_THROW(writer.write({{"record","upper"},{"weights",j::Json::array({nested})}}),std::invalid_argument);EXPECT_EQ(output.str(),"CPJCB001");
  EXPECT_THROW(writer.write({{"record","upper"},{"weights",std::vector<double>(2063,0.)}}),std::invalid_argument);EXPECT_EQ(output.str(),"CPJCB001");
}
