// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <fstream>
#include <iomanip>
#include "general_opportunity_input.hpp"
#include "contact_window_test_fixture.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
ContactWindowInput source()
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  return window_test::input(TerminalOfflineScenarioId::kStatic,c.initial_state,c.initial_previous_control,0,1);
}
template<class V> void emit(std::ostream & f,const V & v)
{f << '[';for(std::size_t k=0;k<v.size();++k){if(k){f << ',';}f << v[k];}f << ']';}
TEST(ContactGeneralOpportunity, AllCoveredEndpointsHorizonBoundaryAndMissingSource)
{
  const std::array<std::size_t,5> expected_count{20,6,5,19,0};
  for(int scenario=0;scenario<5;++scenario){
    auto in=source();auto & p=in.forecast.packet;
    if(scenario==1 || scenario==2){double h=p.points.at(60).mean.relative_time_s;
      if(scenario==2){h=std::nextafter(h,0.);}for(auto & channel:p.channels){channel.trusted_horizon_s=h;}}
    if(scenario==3){in.forecast.points.erase(in.forecast.points.begin()+50);}
    if(scenario==4){in.forecast.initial.contact_time_error_s=.001;}
    const auto out=generate_contact_opportunities(in,1000.,ContactPredictionPurpose::kOfflineKnownSynthetic);
    ASSERT_EQ(out.status,ContactPredictionStatus::kAccepted)<<out.reason;
    EXPECT_EQ(out.times_s.size(),expected_count[scenario]);
    const auto name="general_"+std::to_string(scenario)+".json";ASSERT_FALSE(std::filesystem::exists(name));
    std::ofstream f(name);ASSERT_TRUE(f);f << std::setprecision(17);
    f << "{\"now\":1000,\"origin\":" << p.origin_time_s << ",\"radius\":" << in.forecast.initial.contact_time_error_s
      << ",\"horizon\":" << p.channels.front().trusted_horizon_s << ",\"last_tau\":" << p.points.back().mean.relative_time_s
      << ",\"coarse\":";std::vector<double> coarse;for(const auto t:in.forecast.request.trajectory.node_times_s){coarse.push_back(1000.+t);}emit(f,coarse);
    f << ",\"source\":";std::vector<double> dense;for(const auto & point:in.forecast.points){dense.push_back(point.time_s);}emit(f,dense);
    f << ",\"times\":";emit(f,out.times_s);f << '}';
  }
}
TEST(ContactGeneralOpportunity, InvalidStaleScopeAndRuntimeCannotProduceEndpoints)
{
  for(int scenario=0;scenario<5;++scenario){
    auto in=source();auto purpose=ContactPredictionPurpose::kOfflineKnownSynthetic;
    if(scenario==0){in.forecast.initial.relative_clock_error_s=NAN;}
    if(scenario==1){in.forecast.packet.maximum_observation_age_s=-1;}
    if(scenario==2){in.forecast.packet.channels[2].scope=ContactPredictionScope::kNotCalibrated;}
    if(scenario==3){purpose=ContactPredictionPurpose::kRuntime;}
    if(scenario==4){in.forecast.points.front().point_index=999;}
    const auto out=generate_contact_opportunities(in,1000.,purpose);
    EXPECT_NE(out.status,ContactPredictionStatus::kAccepted);EXPECT_TRUE(out.times_s.empty());
  }
}
TEST(ContactGeneralOpportunity, GeneratedEndpointsFeedActualBoundWitnessWithoutInjectedTime)
{
  window_test::Harness f(1);f.confirmed();auto in=source();
  in.forecast.extrapolate_reservation_increments=true;
  in.forecast.use_fixed_step_validated_refinement=true;in.forecast.use_fixed_step_nominal=true;
  const auto generated=generate_contact_opportunities(in,1000.,ContactPredictionPurpose::kOfflineKnownSynthetic);
  ASSERT_EQ(generated.times_s.size(),20U);in.terminal_times_s=generated.times_s;
  const auto out=f.tick(in);ASSERT_TRUE(out.command)<<out.reason;ASSERT_TRUE(out.evidence);
  EXPECT_EQ(out.state,ContactWindowState::COMMIT);EXPECT_EQ(out.attempts.back().evaluation.status,ContactTerminalStatus::kBound);
  EXPECT_EQ(out.terminal_time_s,out.attempts.back().terminal_time_s);
  terminal_nmpc_replay::Snapshot snapshot;snapshot.request=out.evidence->request;
  terminal_nmpc_replay::write_snapshot_json("generated_accepted_request.json",snapshot);
  terminal_nmpc_replay::write_result_json("generated_accepted_result.json",out.evidence->solve);
}
TEST(ContactGeneralOpportunity, ExplicitLongestHorizonUsesSameSetAndActualWitness)
{
  window_test::Harness f(1);f.confirmed();auto in=source();
  in.forecast.extrapolate_reservation_increments=true;
  in.forecast.use_fixed_step_validated_refinement=true;in.forecast.use_fixed_step_nominal=true;
  in.terminal_times_s=generate_contact_opportunities(in,1000.,ContactPredictionPurpose::kOfflineKnownSynthetic).times_s;
  const auto original=in.terminal_times_s;in.prefer_longest_horizon=true;
  const auto out=f.tick(in);ASSERT_TRUE(out.command)<<out.reason;ASSERT_TRUE(out.evidence);
  EXPECT_EQ(out.terminal_time_s,original.back());EXPECT_EQ(out.attempts.front().terminal_time_s,original.back());
  EXPECT_EQ(in.terminal_times_s,original);EXPECT_EQ(out.attempts.front().evaluation.status,ContactTerminalStatus::kBound);
  terminal_nmpc_replay::Snapshot snapshot;snapshot.request=out.evidence->request;
  terminal_nmpc_replay::write_snapshot_json("generated_longest_request.json",snapshot);
  terminal_nmpc_replay::write_result_json("generated_longest_result.json",out.evidence->solve);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
