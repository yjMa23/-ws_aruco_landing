// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "backend.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <cstdlib>
#include <iostream>
#include <iomanip>
#include <cfenv>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
using Json=nlohmann::json;
namespace
{
namespace witness=aruco_precision_landing_cpp::square_root_joint_support_offline;
Clock::time_point deadline() {return Clock::now()+std::chrono::seconds(5);}
ExistingUpper existing(const Json & u)
{
  ExistingUpper out;out.numeric=u.at("numeric").get<std::vector<double>>();out.initial_rows=u.at("initial_rows");out.physical_rows=u.at("physical_rows");
  const auto & raw=u.at("raw");out.raw.upper=raw.at("upper");auto & c=out.raw.certificate;c.bound=raw.at("sparse_bound");
  for(std::size_t i=0;i<raw.at("rows").size();++i) {c.rows[i]=raw.at("rows").at(i);c.weights[i]=raw.at("weights").at(i);}c.size=raw.at("rows").size();
  auto & f=out.raw.fallback;f.primal=raw.at("fallback").at("primal").get<std::vector<double>>();f.backend_attempted=raw.at("backend_attempted");
  if(f.backend_attempted) {const auto & b=raw.at("backend");f.backend.valid=b.at("valid");f.backend.status=b.at("status");f.backend.iterations=b.at("iterations");
    f.backend.primal=b.at("primal").get<std::vector<double>>();f.backend.dual=b.at("dual").get<std::vector<double>>();f.backend.certified_bound=b.at("bound");}
  return out;
}
Json intervals(const std::vector<Interval> & values)
{Json out=Json::array();for(auto x:values) {out.push_back({x.lo,x.hi});}return out;}
Json lower_record(const Lower & l)
{
  const auto & w=l.witness;return {{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},
    {"phase",l.phase_called?Json{{"valid",l.phase.valid},{"status",l.phase.status},{"primal",l.phase.primal},{"dual",l.phase.dual},{"iterations",l.phase.iterations}}:Json(nullptr)},
    {"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},
    {"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}};
}
Json upper_proof(const Problem & p,const std::vector<double> & q,const Json & source,Interval constant)
{
  std::vector<Interval> residual;for(double x:q) {residual.emplace_back(x);}Interval sum=constant;
  const auto ids=source.at("rows").get<std::vector<int>>();
  const auto weights=source.at("weights").get<std::vector<double>>();
  for(std::size_t i=0;i<ids.size();++i) {const auto row=ids[i];const double w=weights[i];sum=sum+Interval(w)*Interval(row<static_cast<int>(p.b.size())?p.b[row]:1.);
    for(int k=0;k<p.columns;++k) {const double a=row<static_cast<int>(p.b.size())?p.a[row*p.columns+k]:
      ((row-p.b.size())/2==static_cast<std::size_t>(k)?((row-p.b.size())%2?-1.:1.):0.);residual[k]=residual[k]-Interval(w)*Interval(a);}}
  for(auto r:residual) {sum=sum+Interval(r.magnitude());}
  return {{"rows",ids},{"weights",weights},{"residual",intervals(residual)},{"upper",sum.hi}};
}
void record(const Json & row)
{
  if(const char * path=std::getenv("POINT_RAY_RECORDS")) {static bool started=false;std::ofstream out(path,started?std::ios::app:std::ios::trunc);started=true;out<<row.dump()<<'\n';ASSERT_TRUE(out.good());}
}
}
// Removing bounded improvement while keeping the original strict POINT reproduces
// the saved 390 gap; this is a real frozen Backend execution, not a gap-only mock.
TEST(PointRay,SavedCompletePoint390PassesOriginalGate)
{
  std::ifstream input(POINT_RAY_FIXTURE);Json fixture;input>>fixture;const auto & model=fixture.at("model");const auto & jp=model.at("problem");
  const Problem p{jp.at("columns"),jp.at("a").get<std::vector<double>>(),jp.at("b").get<std::vector<double>>()};ASSERT_EQ(p.columns,7);ASSERT_EQ(p.b.size(),664U);
  const auto & saved=fixture.at("upper_records_same_leaf");ASSERT_EQ(saved.size(),2U);const auto q0=saved.at(0).at("q").get<std::vector<double>>(),q=saved.at(1).at("q").get<std::vector<double>>();
  const auto u0=existing(saved.at(0)),u1=existing(saved.at(1));int calls=0;
  Backend backend({{model.at("id"),model.at("axis"),model.at("revision"),p}},[&](int leaf,const std::vector<double> & direction) {
    EXPECT_EQ(leaf,0);EXPECT_EQ(direction,calls==0?q0:q);return ++calls==1?u0:u1;});
  ASSERT_TRUE(backend.upper(0,q0,deadline()).oracle.admitted);const auto current=backend.upper(0,q,deadline());ASSERT_TRUE(current.oracle.admitted)<<current.reason;
  const auto lower=backend.lower(0,q,deadline());ASSERT_TRUE(lower.admitted)<<lower.reason;ASSERT_EQ(lower.witness.kind,"POINT");ASSERT_FALSE(lower.phase_called);
  ASSERT_TRUE(witness::numeric_point(p,lower.bound_raw));ASSERT_TRUE(witness::strict_point(p,lower.witness.point,deadline()));ASSERT_EQ(calls,2);
  const auto & query=fixture.at("query");const Interval constant(query.at("constant_interval").at(0),query.at("constant_interval").at(1));
  const auto & group=fixture.at("group_record");Json saved_proof;
  for(const auto & proof:group.at("proofs")) {if(proof.at("leaf")==fixture.at("leaf")) {saved_proof=proof;}}
  ASSERT_FALSE(saved_proof.is_null());const auto proof=upper_proof(p,q,saved_proof,constant);ASSERT_EQ(proof.at("upper"),saved_proof.at("upper"));
  Interval global=constant;for(int k=0;k<p.columns;++k) {global=global+Interval(q[k])*lower.point[k];}
  const double U=proof.at("upper"),oldL=group.at("lower");
  record({{"case","saved_complete_point_390"},{"problem",jp},{"q",q},{"constant_interval",query.at("constant_interval")},{"upper_proof",proof},
    {"lower",lower_record(lower)},{"lower_bound",global.lo},{"raw_upper",current.raw.upper},{"old_global_lower",oldL},{"old_backend_point",u1.raw.fallback.backend.primal},
    {"saved_upper_raw",saved.at(1)},{"current_numeric",current.numeric},{"current_oracle_weights",current.oracle.weights},{"existing_query_calls",calls}});
  std::cout<<"SAVED_390 U="<<std::setprecision(17)<<U<<" L="<<global.lo<<" gap="<<U-global.lo<<" phase="<<lower.phase_called<<'\n';
  EXPECT_GT(global.lo,oldL);EXPECT_LE(U-global.lo,1e-9*std::max(1.,std::abs(global.lo)));
}
namespace
{
Problem box_problem(int n,bool explicit_box=true)
{
  Problem p;p.columns=n;p.a.assign(2*n*n,0.);p.b.assign(2*n,1.);
  if(explicit_box) {for(int j=0;j<n;++j) {p.a[(2*j)*n+j]=1.;p.a[(2*j+1)*n+j]=-1.;}}return p;
}
ExistingUpper analytic(const Problem & p,const std::vector<double> & x,const std::vector<double> & q,bool explicit_box=true)
{
  ExistingUpper out;out.initial_rows=0;out.physical_rows=p.b.size()-2*p.columns;out.numeric=x;out.raw.fallback.primal=x;
  for(int k=0;k<p.columns;++k) {if(q[k]!=0.) {const auto i=out.raw.certificate.size++;out.raw.certificate.rows[i]=(explicit_box?0:p.b.size())+2*k+(q[k]<0.);
    out.raw.certificate.weights[i]=std::abs(q[k]);out.raw.upper+=std::abs(q[k]);}}
  out.raw.certificate.bound=out.raw.upper;return out;
}
}
TEST(PointRay,CompleteRowsAndImplicitBoxImproveOnlyTheCurrentStrictPoint)
{
  for(int n:{2,7}) {for(bool explicit_box:{true,false}) {auto p=box_problem(n,explicit_box);std::vector<double> x(n,.2),q(n,0.);q[0]=1.;int calls=0;
    Backend b({{0,0,1,p}},[&](int,const std::vector<double> & direction) {++calls;return analytic(p,x,direction,explicit_box);});
    const auto u=b.upper(0,q,deadline());ASSERT_TRUE(u.oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted)<<l.reason;
    EXPECT_FALSE(l.phase_called);EXPECT_EQ(l.witness.kind,"POINT");EXPECT_GT(l.witness.value.lo,.59);EXPECT_LT(l.witness.value.hi,.61);
    EXPECT_TRUE(witness::numeric_point(p,l.bound_raw));EXPECT_TRUE(witness::strict_point(p,l.witness.point,deadline()));EXPECT_EQ(calls,1);
    Json sparse={{"rows",Json::array()},{"weights",Json::array()}};for(std::size_t k=0;k<u.oracle.weights.size();++k) {if(u.oracle.weights[k]>0.) {sparse["rows"].push_back(k);sparse["weights"].push_back(u.oracle.weights[k]);}}
    record({{"case",std::string("analytic_box_")+std::to_string(n)+(explicit_box?"_explicit":"_implicit")},{"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},
      {"q",q},{"constant_interval",{0.,0.}},{"upper_proof",upper_proof(p,q,sparse,Interval(0.))},{"lower",lower_record(l)},{"lower_bound",l.witness.value.lo},{"tight_required",false}});}}
}
TEST(PointRay,ZeroDirectionAndBlockedBoundaryRetainOldStrictPoint)
{
  const auto p=box_problem(2,false);
  for(const auto & q:std::vector<std::vector<double>>{{0.,0.},{1.,0.}}) {const std::vector<double> x{1.,0.};int calls=0;
    Backend b({{0,0,0,p}},[&](int,const std::vector<double> & direction) {++calls;auto u=analytic(p,x,direction,false);u.raw.upper=2.;return u;});
    ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted)<<l.reason;
    EXPECT_FALSE(l.phase_called);EXPECT_EQ(l.witness.point,x);EXPECT_EQ(l.bound_raw,x);EXPECT_EQ(calls,1);}
}
TEST(PointRay,LocalTightPointDoesNotSpendASecondCandidate)
{
  auto p=box_problem(2);p.a.insert(p.a.end(),{1.,0.});p.b.push_back(.9);const std::vector<double> x{.9-1e-13,0.},q{1.,0.};
  Backend b({{0,0,0,p}},[&](int,const std::vector<double> &) {auto u=analytic(p,x,q);u.raw.upper=u.raw.certificate.bound=.9;u.raw.certificate.rows[0]=4;return u;});
  ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted)<<l.reason;
  EXPECT_EQ(l.witness.point,x);EXPECT_EQ(l.bound_raw,x);EXPECT_FALSE(l.phase_called);
}
TEST(PointRay,OverflowKeepsOldPointWhileExpiredDeadlineStillLocksBackend)
{
  auto p=box_problem(2);p.a.insert(p.a.end(),{1e308,0.});p.b.push_back(1e300);const std::vector<double> x{0.,0.},q{1e308,0.};
  Backend b({{0,0,0,p}},[&](int,const std::vector<double> & direction) {return analytic(p,x,direction);});
  ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted)<<l.reason;EXPECT_EQ(l.witness.point,x);EXPECT_FALSE(l.phase_called);
  const auto expired=b.lower(0,q,Clock::now()-std::chrono::seconds(1));EXPECT_FALSE(expired.admitted);EXPECT_EQ(expired.reason,"DEADLINE");
  EXPECT_FALSE(b.upper(0,q,deadline()).oracle.admitted);
}
TEST(PointRay,NoAdditionalOfferPreservesAllTwentyOneOriginalSlots)
{
  const auto p=box_problem(2);const std::vector<double> q{1.,0.};int calls=0;
  Backend b({{0,0,0,p}},[&](int,const std::vector<double> & direction) {return analytic(p,{.01*++calls,0.},direction);});
  for(int i=0;i<21;++i) {ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted)<<i<<' '<<l.reason;EXPECT_FALSE(l.phase_called);}
  ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto exhausted=b.lower(0,q,deadline());EXPECT_FALSE(exhausted.admitted);EXPECT_EQ(exhausted.reason,"WITNESS_CAPACITY");EXPECT_EQ(calls,22);
}
TEST(PointRay,NewBackendStateCannotInheritAnEarlierPolishedPoint)
{
  const auto p=box_problem(2);const std::vector<double> q{1.,0.};std::vector<double> values;
  for(double seed:{.2,-.2}) {Backend b({{0,0,0,p}},[&](int,const std::vector<double> & direction) {return analytic(p,{seed,0.},direction);});
    ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted);EXPECT_FALSE(l.phase_called);values.push_back(l.witness.value.lo);}
  ASSERT_EQ(values.size(),2U);EXPECT_GT(values[0],.59);EXPECT_LT(values[1],.41);EXPECT_LT(values[1],values[0]);
}

class SavedEndpointRegression:public testing::TestWithParam<int> {};
TEST_P(SavedEndpointRegression,CurrentBackendRetainsOriginalEndpointGate)
{
  std::ifstream input(POINT_RAY_REGRESSIONS);Json all;input>>all;const auto & fixture=all.at(GetParam());const auto & model=fixture.at("model"),jp=model.at("problem");
  const Problem p{jp.at("columns"),jp.at("a").get<std::vector<double>>(),jp.at("b").get<std::vector<double>>()};const auto & actions=fixture.at("actions");
  std::vector<Json> uppers;for(const auto & action:actions) {if(action.at("record")=="upper") {uppers.push_back(action);}}
  std::size_t calls=0;Backend b({{model.at("id"),model.at("axis"),model.at("revision"),p}},[&](int leaf,const std::vector<double> & q) {
    EXPECT_EQ(leaf,0);EXPECT_LT(calls,uppers.size());const auto & saved=uppers.at(calls++);EXPECT_EQ(q,saved.at("q").get<std::vector<double>>());return existing(saved);});
  Lower current;std::vector<double> source_q;int phases=0,original_phases=0;
  for(const auto & action:actions) {const auto q=action.at("q").get<std::vector<double>>();
    if(action.at("record")=="upper") {const auto u=b.upper(0,q,deadline());ASSERT_TRUE(u.oracle.admitted)<<u.reason;}
    else {current=b.lower(0,q,deadline());ASSERT_TRUE(current.admitted)<<current.reason;source_q=q;phases+=current.phase_called;original_phases+=action.at("phase_called").get<bool>();}}
  ASSERT_EQ(calls,uppers.size());EXPECT_EQ(phases,original_phases);
  const auto & query=fixture.at("query");const auto q=query.at("q").get<std::vector<double>>();const auto ci=query.at("constant_interval");const Interval constant(ci.at(0),ci.at(1));
  const auto proof=upper_proof(p,q,fixture.at("leaf_upper_proof"),constant);ASSERT_EQ(proof.at("upper"),fixture.at("leaf_upper_proof").at("upper"));
  Interval low=constant;for(int k=0;k<p.columns;++k) {low=low+Interval(q[k])*current.point[k];}
  const double U=fixture.at("group_record").at("upper"),oldL=fixture.at("group_record").at("lower");EXPECT_GE(U,proof.at("upper").get<double>());
  record({{"case",fixture.at("case")},{"problem",jp},{"q",q},{"witness_q",source_q},{"constant_interval",ci},{"upper_proof",proof},{"global_upper",U},
    {"lower",lower_record(current)},{"lower_bound",low.lo},{"old_global_lower",oldL},{"source_group",fixture.at("source_group")},{"source_members",fixture.at("source_members")},
    {"existing_query_calls",calls},{"phase_calls",phases},{"original_phase_calls",original_phases}});
  std::cout<<fixture.at("case")<<" U="<<std::setprecision(17)<<U<<" L="<<low.lo<<" gap="<<U-low.lo<<" phase="<<phases<<'\n';
  EXPECT_LE(low.lo,U);EXPECT_LE(U-low.lo,1e-9*std::max(1.,std::abs(low.lo)));
}
INSTANTIATE_TEST_SUITE_P(FrozenActualSavedEndpoints,SavedEndpointRegression,testing::Values(0,1,2,3));
TEST(PointRay,TinyFiniteDirectionWithValidLooseUpperPreservesTrueNonTightResult)
{
  const auto p=box_problem(2);const std::vector<double> seed{0.,0.},q{std::numeric_limits<double>::denorm_min()*1024.,0.};int calls=0;
  Backend b({{0,0,0,p}},[&](int,const std::vector<double> & direction) {++calls;auto u=analytic(p,seed,direction);u.raw.upper=u.raw.certificate.bound=1.;return u;});
  ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted)<<l.reason;
  EXPECT_FALSE(l.phase_called);EXPECT_TRUE(witness::strict_point(p,l.witness.point,deadline()));EXPECT_EQ(calls,1);
  EXPECT_GT(1.-l.witness.value.lo,1e-9);EXPECT_TRUE(std::isfinite(l.witness.value.lo));
}
TEST(PointRay,PublicRoundingEnvironmentFailureStillRejectsAndLatches)
{
  const auto p=box_problem(2);const std::vector<double> q{1.,0.};Backend b({{0,0,0,p}},[&](int,const std::vector<double> & d) {return analytic(p,{0.,0.},d);});
  ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const int saved=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  const auto l=b.lower(0,q,deadline());ASSERT_EQ(std::fesetround(saved),0);EXPECT_FALSE(l.admitted);EXPECT_EQ(l.reason,"ROUNDING_ENVIRONMENT");
  EXPECT_FALSE(b.upper(0,q,deadline()).oracle.admitted);
}
TEST(PointRay,AffineCancellationNeverChangesTheOriginalGlobalGate)
{
  const auto p=box_problem(2);const std::vector<double> seed{1.-5e-10,0.},q{3.,0.};Backend b({{0,0,0,p}},[&](int,const std::vector<double> & d) {return analytic(p,seed,d);});
  ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted);EXPECT_EQ(l.witness.point,seed);
  Interval low(-3.);for(std::size_t k=0;k<q.size();++k) {low=low+Interval(q[k])*l.point[k];}
  EXPECT_GT(0.-low.lo,1e-9*std::max(1.,std::abs(low.lo)));EXPECT_FALSE(l.phase_called);
}
TEST(PointRay,AdjacentBoundaryCandidatesStillNeedTheOriginalStrictPointGate)
{
  const auto p=box_problem(2);const std::vector<double> q{1.,0.};double adjacent=1.;int checked=0;
  for(int k=0;k<24;++k) {adjacent=std::nextafter(adjacent,0.);const std::vector<double> seed{adjacent,0.};if(!witness::strict_point(p,seed,deadline())) {continue;}
    witness::WitnessBank old(p);ASSERT_TRUE(old.offer(seed,deadline()));const auto before=old.bound(q,seed,deadline());Backend b({{0,0,0,p}},[&](int,const std::vector<double> & d) {auto u=analytic(p,seed,d);u.raw.upper=u.raw.certificate.bound=2.;return u;});
    ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted)<<l.reason;EXPECT_TRUE(witness::numeric_point(p,l.bound_raw));
    EXPECT_TRUE(witness::strict_point(p,l.witness.point,deadline()));EXPECT_GE(l.witness.value.lo,before.value.lo);EXPECT_FALSE(l.phase_called);++checked;}
  EXPECT_GT(checked,0);
}
TEST(PointRay,NegativeDirectionUsesTheSameCompleteBoxContractInTwoAndSevenDimensions)
{
  for(int n:{2,7}) {const auto p=box_problem(n);std::vector<double> seed(n,0.),q(n,0.);seed[0]=-.2;q[0]=-1.;int calls=0;
    Backend b({{0,0,0,p}},[&](int,const std::vector<double> & d) {++calls;return analytic(p,seed,d);});ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);
    const auto l=b.lower(0,q,deadline());ASSERT_TRUE(l.admitted);EXPECT_GT(l.witness.value.lo,.59);EXPECT_LT(l.witness.point[0],-.59);
    EXPECT_TRUE(witness::strict_point(p,l.witness.point,deadline()));EXPECT_FALSE(l.phase_called);EXPECT_EQ(calls,1);}
}

TEST(PointRayOverflow,OptionalRecertOverflowKeepsOriginalStrictPointAndBackendUsable)
{
  Problem p;p.columns=7;p.a.assign(3*7,0.);p.a[2]=-1.;p.a[7]=1.;p.a[14+1]=1.;p.b={-.6,1.,1.};
  for(int k=0;k<7;++k) {for(double sign:{1.,-1.}) {std::vector<double> row(7,0.);row[k]=sign;p.a.insert(p.a.end(),row.begin(),row.end());p.b.push_back(1.);}}
  const std::vector<double> q{1e308,1e308,-1e308,0.,0.,0.,0.},base{.8,.8,.8,0.,0.,0.,0.};ASSERT_TRUE(witness::strict_point(p,base,deadline()));
  std::vector<Interval> residual;for(double x:q) {residual.emplace_back(x);}Interval upper;
  for(int r=0;r<3;++r) {upper=upper+Interval(1e308)*Interval(p.b[r]);for(int k=0;k<7;++k) {residual[k]=residual[k]-Interval(1e308)*Interval(p.a[r*7+k]);}}
  for(auto r:residual) {upper=upper+Interval(r.magnitude());}ASSERT_TRUE(std::isfinite(upper.hi));
  int calls=0;Backend b({{0,0,0,p}},[&](int,const std::vector<double> & direction) {++calls;EXPECT_EQ(direction,q);ExistingUpper u;u.initial_rows=u.physical_rows=3;u.numeric=base;u.raw.fallback.primal=base;
    u.raw.upper=u.raw.certificate.bound=upper.hi;u.raw.certificate.size=3;for(int r=0;r<3;++r) {u.raw.certificate.rows[r]=r;u.raw.certificate.weights[r]=1e308;}return u;});
  ASSERT_TRUE(b.upper(0,q,deadline()).oracle.admitted);const auto result=b.lower(0,q,deadline());
  nlohmann::json rs=nlohmann::json::array();for(auto r:residual) {rs.push_back({r.lo,r.hi});}
  record({{"case","optional_recert_overflow"},{"problem",{{"columns",7},{"a",p.a},{"b",p.b}}},{"q",q},{"constant_interval",{0.,0.}},
    {"upper_proof",{{"rows",{0,1,2}},{"weights",{1e308,1e308,1e308}},{"residual",rs},{"upper",upper.hi}}},
    {"lower",lower_record(result)},{"lower_bound",result.witness.value.lo},{"raw_upper",upper.hi},{"base_point",base},{"tight_required",false}});
  std::cout<<"OPTIONAL_RECERT admitted="<<result.admitted<<" reason="<<result.reason<<" U="<<upper.hi<<'\n';
  EXPECT_TRUE(result.admitted)<<result.reason;EXPECT_FALSE(result.phase_called);EXPECT_EQ(result.witness.kind,"POINT");EXPECT_EQ(result.witness.point,base);EXPECT_EQ(result.bound_raw,base);
  EXPECT_EQ(result.point.size(),7U);EXPECT_TRUE(b.upper(0,q,deadline()).oracle.admitted);EXPECT_EQ(calls,2);
  // 同一有效P下，原候选目标认证本身溢出仍须失败和锁存，不能被optional回退吞掉。
  const std::vector<double> original_bad{.9,.9,.7,0.,0.,0.,0.};int original_calls=0;
  ASSERT_TRUE(witness::strict_point(p,original_bad,deadline()));
  Backend original_error({{0,0,0,p}},[&](int,const std::vector<double> &) {++original_calls;ExistingUpper u;u.initial_rows=u.physical_rows=3;u.numeric=original_bad;u.raw.fallback.primal=original_bad;
    u.raw.upper=u.raw.certificate.bound=upper.hi;u.raw.certificate.size=3;for(int r=0;r<3;++r) {u.raw.certificate.rows[r]=r;u.raw.certificate.weights[r]=1e308;}return u;});
  ASSERT_TRUE(original_error.upper(0,q,deadline()).oracle.admitted);const auto original_failure=original_error.lower(0,q,deadline());
  EXPECT_FALSE(original_failure.admitted);EXPECT_EQ(original_failure.reason,"unbounded interval");
  EXPECT_FALSE(original_error.upper(0,q,deadline()).oracle.admitted);EXPECT_EQ(original_calls,1);
}

