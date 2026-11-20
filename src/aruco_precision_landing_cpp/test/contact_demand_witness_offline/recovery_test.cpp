// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "backend.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <cstdlib>
#include <fstream>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
using Json=nlohmann::json;
namespace
{
namespace witness=aruco_precision_landing_cpp::square_root_joint_support_offline;
Clock::time_point deadline() {return Clock::now()+std::chrono::seconds(5);}
Json intervals(const std::vector<Interval> & values)
{Json out=Json::array();for(auto x:values) {out.push_back({x.lo,x.hi});}return out;}
Json lower_record(const Lower & l)
{
  const auto & w=l.witness;return {{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},
    {"phase",l.phase_called?Json{{"valid",l.phase.valid},{"status",l.phase.status},{"primal",l.phase.primal},{"dual",l.phase.dual},{"iterations",l.phase.iterations}}:Json(nullptr)},
    {"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},
    {"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}};
}
ExistingUpper existing(const Json & u)
{
  ExistingUpper out;out.numeric=u.at("numeric").get<std::vector<double>>();out.initial_rows=u.at("initial_rows");out.physical_rows=u.at("physical_rows");
  const auto & raw=u.at("raw");out.raw.upper=raw.at("upper");auto & c=out.raw.certificate;c.bound=raw.at("sparse_bound");
  for(std::size_t i=0;i<raw.at("rows").size();++i) {c.rows[i]=raw.at("rows").at(i);c.weights[i]=raw.at("weights").at(i);}c.size=raw.at("rows").size();
  auto & f=out.raw.fallback;f.primal=raw.at("fallback").at("primal").get<std::vector<double>>();f.backend_attempted=raw.at("backend_attempted");
  if(f.backend_attempted) {const auto & b=raw.at("backend");f.backend.valid=b.at("valid");f.backend.status=b.at("status");f.backend.primal=b.at("primal").get<std::vector<double>>();f.backend.dual=b.at("dual").get<std::vector<double>>();f.backend.certified_bound=b.at("bound");}
  return out;
}
Json upper_proof(const Problem & p,const std::vector<double> & q,const std::vector<double> & weights,Interval constant)
{
  std::vector<Interval> residual;for(double x:q) {residual.emplace_back(x);}Interval sum=constant;Json ids=Json::array(),positive=Json::array();
  for(std::size_t i=0;i<weights.size();++i) {const double w=weights[i];if(w==0.) {continue;}ids.push_back(i);positive.push_back(w);
    sum=sum+Interval(w)*Interval(i<p.b.size()?p.b[i]:1.);
    for(int k=0;k<p.columns;++k) {const double a=i<p.b.size()?p.a[i*p.columns+k]:((i-p.b.size())/2==static_cast<std::size_t>(k)?((i-p.b.size())%2?-1.:1.):0.);residual[k]=residual[k]-Interval(w)*Interval(a);}}
  for(auto r:residual) {sum=sum+Interval(r.magnitude());}
  return {{"rows",ids},{"weights",positive},{"residual",intervals(residual)},{"upper",sum.hi}};
}
void record(const Json & value)
{
  if(const auto * path=std::getenv("DEMAND_RECOVERY_RECORDS")) {std::ofstream out(path,std::ios::app);out<<value.dump()<<'\n';ASSERT_TRUE(out.good());}
}
void check_lower(const Problem & p,const std::vector<double> & q,const Lower & l)
{
  ASSERT_TRUE(l.admitted)<<l.reason;ASSERT_TRUE(l.witness.valid);ASSERT_EQ(l.point.size(),static_cast<std::size_t>(p.columns));
  if(l.phase_called) {ASSERT_TRUE(l.phase.valid);ASSERT_EQ(l.phase.status,0);ASSERT_EQ(l.phase.primal.size(),static_cast<std::size_t>(p.columns+1));
    EXPECT_TRUE(witness::strict_point(p,{l.phase.primal.begin(),l.phase.primal.begin()+p.columns},deadline()));}
  if(l.witness.kind=="POINT") {EXPECT_TRUE(witness::strict_point(p,l.witness.point,deadline()));}
  else {EXPECT_EQ(l.witness.kind,"MIX");EXPECT_TRUE(witness::strict_point(p,l.witness.center,deadline()));EXPECT_GT(l.witness.tau,0.);EXPECT_LT(l.witness.tau,1.);}
  Interval score;for(int k=0;k<p.columns;++k) {score=score+Interval(q[k])*l.point[k];}EXPECT_LE(l.witness.value.lo,score.hi);
}
}
TEST(DemandRecovery,CompleteCurrentReferenceRequiresOriginalPhase)
{
  std::ifstream input(DEMAND_RECOVERY_FIXTURE);Json fixture;input>>fixture;const auto & jp=fixture.at("problem");
  const Problem p{jp.at("columns"),jp.at("a").get<std::vector<double>>(),jp.at("b").get<std::vector<double>>()};ASSERT_EQ(p.b.size()+2*p.columns,620U);
  auto seed=existing(fixture.at("seed_upper"));seed.numeric=fixture.at("seed_point").get<std::vector<double>>();const auto current=existing(fixture.at("current_upper"));
  const auto q0=fixture.at("seed_upper").at("q").get<std::vector<double>>(),q=fixture.at("current_upper").at("q").get<std::vector<double>>();
  ASSERT_TRUE(witness::strict_point(p,seed.numeric,deadline()));ASSERT_TRUE(witness::numeric_point(p,current.numeric));EXPECT_FALSE(witness::strict_point(p,current.numeric,deadline()));
  int calls=0;Backend b({{85,2,119,p}},[&](int,const std::vector<double> & direction) {EXPECT_EQ(direction,calls==0?q0:q);return ++calls==1?seed:current;});
  const auto u0=b.upper(0,q0,deadline());ASSERT_TRUE(u0.oracle.admitted)<<u0.reason;const auto l0=b.lower(0,q0,deadline());check_lower(p,q0,l0);EXPECT_FALSE(l0.phase_called);
  const auto u=b.upper(0,q,deadline());ASSERT_TRUE(u.oracle.admitted)<<u.reason;const auto l=b.lower(0,q,deadline());check_lower(p,q,l);
  const auto ci=fixture.at("constant_interval");const Interval constant(ci.at(0),ci.at(1));const auto proof=upper_proof(p,q,u.oracle.weights,constant);Interval low=constant;for(int k=0;k<p.columns;++k) {low=low+Interval(q[k])*l.point[k];}
  record({{"case","complete_current_reference"},{"problem",jp},{"identity",fixture.at("identity")},{"q",q},{"constant_interval",ci},{"upper_proof",proof},{"seed_q",q0},{"seed_lower",lower_record(l0)},{"lower",lower_record(l)},{"lower_bound",low.lo},{"raw_upper",u.raw.upper}});
  EXPECT_EQ(proof.at("rows"),fixture.at("original_upper_proof").at("rows"));EXPECT_EQ(proof.at("weights"),fixture.at("original_upper_proof").at("weights"));
  EXPECT_EQ(proof.at("upper"),fixture.at("original_upper_proof").at("upper"));EXPECT_EQ(calls,2);EXPECT_TRUE(l.phase_called);
  const double upper=proof.at("upper");EXPECT_LE(low.lo,upper);EXPECT_LE(upper-low.lo,1e-9*std::max(1.,std::abs(low.lo)));
}
class NearBoundaryReference:public testing::TestWithParam<std::pair<double,double>> {};
TEST_P(NearBoundaryReference,NumericToleranceCannotBecomeStrictFeasibility)
{
  const auto [slack,violation]=GetParam();const Problem p{2,{1.,0.,1.,0.,-1.,0.,0.,1.,0.,-1.},{0.,1.,1.,1.,1.}};
  const std::vector<double> q0{1.,0.},q{0.,1.},center{-slack,0.},raw{violation,1.};ASSERT_TRUE(witness::strict_point(p,center,deadline()));ASSERT_TRUE(witness::numeric_point(p,raw));ASSERT_FALSE(witness::strict_point(p,raw,deadline()));
  int calls=0;Backend b({{0,0,0,p}},[&](int,const std::vector<double> &) {ExistingUpper x;x.initial_rows=x.physical_rows=1;x.numeric=++calls==1?center:raw;
    x.raw.upper=x.raw.certificate.bound=calls==1?0.:1.;x.raw.certificate.size=1;x.raw.certificate.rows[0]=calls==1?0:3;x.raw.certificate.weights[0]=1.;return x;});
  ASSERT_TRUE(b.upper(0,q0,deadline()).oracle.admitted);const auto l0=b.lower(0,q0,deadline());check_lower(p,q0,l0);
  const auto u=b.upper(0,q,deadline());ASSERT_TRUE(u.oracle.admitted);const auto l=b.lower(0,q,deadline());check_lower(p,q,l);
  const auto proof=upper_proof(p,q,u.oracle.weights,Interval(0.));
  record({{"case","near_boundary"},{"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},{"q",q},{"constant_interval",{0.,0.}},{"upper_proof",proof},{"lower",lower_record(l)},{"lower_bound",l.witness.value.lo},{"raw_upper",u.raw.upper},{"slack",slack},{"violation",violation}});
  EXPECT_TRUE(l.phase_called);EXPECT_EQ(calls,2);EXPECT_LE(1.-l.witness.value.lo,1e-9);EXPECT_LE(l.witness.value.lo,1.);
}
INSTANTIATE_TEST_SUITE_P(StrictOriginalRows,NearBoundaryReference,testing::Values(std::make_pair(1e-12,1e-15),std::make_pair(1e-14,1e-16),std::make_pair(1e-10,1e-13)));
TEST(DemandRecovery,BoundaryPointFallbackRecoversOnceAndReusesPhaseAcrossDirections)
{
  const Problem p{2,std::vector<double>(8,0.),std::vector<double>(4,1.)};const double violation=1e-12;
  const std::vector<double> center{1.,0.},raw{1.+violation,1.},reverse{1.+violation,-1.},q0{1.,0.},q{0.,1.},q1{0.,-1.};
  witness::WitnessBank original(p);ASSERT_TRUE(original.offer(center,deadline()));const auto old=original.bound(q,raw,deadline());
  ASSERT_TRUE(old.valid);ASSERT_EQ(old.kind,"POINT");ASSERT_EQ(old.point,center);ASSERT_TRUE(witness::numeric_point(p,raw));ASSERT_FALSE(witness::strict_point(p,raw,deadline()));
  int calls=0;Backend b({{0,0,0,p}},[&](int,const std::vector<double> & direction) {ExistingUpper x;x.initial_rows=x.physical_rows=0;
    x.numeric=++calls==1?center:(calls==2?raw:reverse);x.raw.upper=x.raw.certificate.bound=1.;x.raw.certificate.size=1;
    x.raw.certificate.rows[0]=4+(direction[1]!=0.?2+(direction[1]<0.):0);x.raw.certificate.weights[0]=1.;return x;});
  ASSERT_TRUE(b.upper(0,q0,deadline()).oracle.admitted);const auto l0=b.lower(0,q0,deadline());check_lower(p,q0,l0);EXPECT_FALSE(l0.phase_called);
  const auto u=b.upper(0,q,deadline());ASSERT_TRUE(u.oracle.admitted);const auto l=b.lower(0,q,deadline());check_lower(p,q,l);EXPECT_TRUE(l.phase_called);EXPECT_LE(1.-l.witness.value.lo,1e-9);
  record({{"case","boundary_point_recovery"},{"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},{"q",q},{"constant_interval",{0.,0.}},
    {"upper_proof",upper_proof(p,q,u.oracle.weights,Interval(0.))},{"lower",lower_record(l)},{"lower_bound",l.witness.value.lo},{"raw_upper",u.raw.upper}});
  const auto u1=b.upper(0,q1,deadline());ASSERT_TRUE(u1.oracle.admitted);const auto l1=b.lower(0,q1,deadline());check_lower(p,q1,l1);EXPECT_FALSE(l1.phase_called);EXPECT_LE(1.-l1.witness.value.lo,1e-9);EXPECT_EQ(calls,3);
  record({{"case","reused_reference"},{"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},{"q",q1},{"constant_interval",{0.,0.}},
    {"upper_proof",upper_proof(p,q1,u1.oracle.weights,Interval(0.))},{"lower",lower_record(l1)},{"lower_bound",l1.witness.value.lo},{"raw_upper",u1.raw.upper}});
}
