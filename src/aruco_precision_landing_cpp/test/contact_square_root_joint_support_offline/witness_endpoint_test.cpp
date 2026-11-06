// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "witness.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <fstream>
namespace q=aruco_precision_landing_cpp::square_root_joint_support_offline;
namespace
{
auto deadline() {return q::Clock::now()+std::chrono::seconds(10);}
TEST(Witness,NearBoundaryCenterRetainsCertifiedCurrentEndpoint)
{
  std::ifstream input(WITNESS_FIXTURE_PATH);ASSERT_TRUE(input.good());nlohmann::json fixture;input>>fixture;
  const auto & source=fixture.at("problem");const q::Problem p{source.at("columns"),source.at("a").get<std::vector<double>>(),source.at("b").get<std::vector<double>>()};
  const auto raw=fixture.at("raw").get<std::vector<double>>(),center=fixture.at("center").get<std::vector<double>>(),direction=fixture.at("q").get<std::vector<double>>();
  ASSERT_EQ(p.columns,7);ASSERT_EQ(p.b.size(),424u);q::WitnessBank bank(p);ASSERT_TRUE(bank.offer(center,deadline()));
  const auto result=bank.bound(direction,raw,deadline());ASSERT_TRUE(result.valid);ASSERT_TRUE(result.numeric_gate);
  const auto & c=fixture.at("constant_interval");q::Interval lower(c.at(0).get<double>(),c.at(1).get<double>());
  for(int j=0;j<p.columns;++j) {
    q::Interval point(result.point[j]);
    if(result.kind=="MIX") {point=(q::Interval(1.)-q::Interval(result.tau))*point+q::Interval(result.tau)*q::Interval(result.center[j]);}
    lower=lower+q::Interval(direction[j])*point;
  }
  // 固定原六行证书的U，检验真实完整P下的严格下界能通过原全局门。
  const double upper=fixture.at("upper");EXPECT_GE(upper,lower.lo);EXPECT_LE(upper-lower.lo,1e-9);
}
}
