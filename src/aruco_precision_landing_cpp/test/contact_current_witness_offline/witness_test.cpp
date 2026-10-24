// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_demand_witness_offline/backend.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <fstream>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
using Json=nlohmann::json;
/** @brief 只读实际全P回归Mock，追加重复box适配原持久回调合同；不作为现场原语/源。 */
TEST(CurrentWitnessChoice,RetainedFullProblemSelectsActualNativeStrictPointWithoutPhase)
{
  std::ifstream in(WITNESS_FIXTURE_PATH);Json fixture;in>>fixture;const auto & model=fixture.at("model"), & p=model.at("problem"), & record=fixture.at("upper"), & raw=record.at("raw");
  Problem original{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()};auto augmented=original;
  for(int k=0;k<original.columns;++k) {for(int sign:{1,-1}) {for(int j=0;j<original.columns;++j) {augmented.a.push_back(j==k?sign:0.);}augmented.b.push_back(1.);}}
  int calls=0;Backend b({{model.at("id"),model.at("axis"),model.at("revision"),augmented}},[&](int,const std::vector<double> &) {
    ++calls;ExistingUpper x;x.initial_rows=x.physical_rows=original.b.size();x.numeric=record.at("numeric").get<std::vector<double>>();x.raw.upper=raw.at("upper");
    auto & c=x.raw.certificate;c.bound=raw.at("sparse_bound");c.size=raw.at("rows").size();for(int k=0;k<c.size;++k) {c.rows[k]=raw.at("rows").at(k);c.weights[k]=raw.at("weights").at(k);}
    const auto & n=raw.at("backend");auto & backend=x.raw.fallback.backend;x.raw.fallback.backend_attempted=raw.at("backend_attempted");backend.valid=n.at("valid");backend.status=n.at("status");backend.iterations=n.at("iterations");
    backend.primal=n.at("primal").get<std::vector<double>>();backend.dual=n.at("dual").get<std::vector<double>>();backend.certified_bound=n.at("bound");x.raw.fallback.primal=raw.at("fallback").at("primal").get<std::vector<double>>();return x;
  });
  const auto q=record.at("q").get<std::vector<double>>(),native=raw.at("backend").at("primal").get<std::vector<double>>();const auto deadline=Clock::now()+std::chrono::seconds(1);
  const auto u=b.upper(0,q,deadline);ASSERT_TRUE(u.oracle.admitted)<<u.reason;const auto l=b.lower(0,q,deadline);ASSERT_TRUE(l.admitted)<<l.reason;
  EXPECT_EQ(calls,1);EXPECT_FALSE(l.phase_called);EXPECT_EQ(l.witness.kind,"POINT");EXPECT_EQ(l.witness.point,native);
  EXPECT_TRUE(aruco_precision_landing_cpp::square_root_joint_support_offline::strict_point(original,l.witness.point,deadline));
  const Interval c=Interval(fixture.at("query").at("pad").get<double>())+Interval(model.at("spec").at("offset").get<double>());
  const double lower=(c+Interval(l.witness.value.lo)).lo;EXPECT_LE(fixture.at("group").at("upper").get<double>()-lower,1e-9);
}
