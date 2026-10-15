// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "contact_window_test_fixture.hpp"
using namespace aruco_precision_landing_cpp;
#include "frozen_cold_requests.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>

/** @brief 原delay-prefix球递推；只依赖原误差/实际held控制/原时间网格，不伪造过去状态。 */
ContactRigidBodyErrorBounds delayed_error(const ContactTerminalCandidateInput & input, int points)
{
  auto error=input.initial.execution.uav;
  const auto up=[](double x){return std::nextafter(x,INFINITY);};
  const auto add=[&](double a,double b){return a==0.?b:b==0.?a:up(a+b);};
  const auto mul=[&](double a,double b){return a==0.||b==0.?0.:up(a*b);};
  const double thrust=input.initial.execution.previous_control.collective_thrust_n;
  for (int j=0;j<points;++j) {
    const double dt=up(input.points[j+1].time_s-input.points[j].time_s);
    const double theta=std::min(3.14159265358979323846,add(add(error.orientation_rad,mul(.0001,dt)),1e-10));
    const double acceleration=add(up(.001/input.request.parameters.mass_kg),
      mul(up(add(std::abs(thrust),.001)/input.request.parameters.mass_kg),std::min(2.,theta)));
    error.position_m=add(add(add(error.position_m,mul(error.velocity_mps,dt)),mul(mul(acceleration,mul(dt,dt)),.5)),1e-10);
    error.velocity_mps=add(add(error.velocity_mps,mul(acceleration,dt)),1e-10);
    error.orientation_rad=theta;error.angular_velocity_radps=.0001;
  }
  return error;
}

TEST(RecommitOriginalOuter, AllOriginalColdFailuresMustPassCompleteCoverageAndOriginalCandidate50ms)
{
  for (const auto & row:frozen_cold_requests()) {
    const auto & r=row.request;
    const int scene=r.trajectory.provenance=="SYN_STATIC"?0:r.trajectory.provenance=="SYN_HEAVE"?2:
      r.trajectory.provenance=="SYN_ROLLPITCH"?3:r.trajectory.provenance=="SYN_COMBINED"?4:-1;
    ASSERT_GE(scene,0);const int tick=static_cast<int>(std::llround((r.trajectory.source_time_s-1000.)/.05));
    auto input=window_test::input(static_cast<TerminalOfflineScenarioId>(scene),r.x0,r.previous_control,tick,1).forecast;
    if (r.initial_node_index==1) {
      input.initial.execution.uav=delayed_error(input,10);
      input.initial.point_index=10;
      input.initial.now_s=input.initial.execution_anchor_time_s=input.initial.interval_begin_s=input.initial.interval_end_s=r.request_time_s;
      input.initial.execution.thrust_error_n=.001;
      input.use_delayed_validated_history=true;
    }
    input.request=r;input.terminal_interval_begin_s=*r.fixed_terminal_time_s;
    input.points.erase(std::remove_if(input.points.begin(),input.points.end(),[&](const auto & p){return p.time_s<r.request_time_s || p.time_s>*r.fixed_terminal_time_s;}),input.points.end());
    input.extrapolate_reservation_increments=input.use_fixed_step_validated_refinement=input.use_fixed_step_nominal=true;
    input.initial.execution.previous_thrust_error_n=.001;input.initial.execution.previous_rate_error_radps=.0001;
    ContactTerminalCandidate binder(r.expected_epoch);const auto result=binder.evaluate(input);
    const std::string stem="outer_"+row.stem;ASSERT_FALSE(std::filesystem::exists(stem+"_evaluation.json"));
    terminal_nmpc_replay::Snapshot snapshot;snapshot.request=r;snapshot.initialization_available=false;
    terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
    if (binder.diagnostics()) {terminal_nmpc_replay::write_result_json(stem+"_result.json",*binder.diagnostics());}
    const ContactTerminalContext context{input.initial,*r.fixed_terminal_time_s,.001,.0001,r.request_sequence};
    const auto * w=binder.view(context);if (w) {terminal_nmpc_replay::write_result_json(stem+"_witness.json",w->solve);}
    std::ofstream f(stem+"_evaluation.json");f << std::setprecision(17);
    f << "{\"status\":" << int(result.status) << ",\"reason\":" << std::quoted(result.reason)
      << ",\"elapsed_s\":" << result.elapsed_s << ",\"witness\":" << (w?"true":"false") << ",\"scene\":" << scene << ",\"tick\":" << tick
      << ",\"commands\":0,\"plant_advances\":0}";
    ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<row.stem<<' '<<result.reason;ASSERT_TRUE(w);
    EXPECT_LE(result.elapsed_s,.05)<<row.stem;EXPECT_GT(w->rollout.coverage.path_lower.minCoeff(),0.);
    EXPECT_GT(w->rollout.coverage.terminal_lower.minCoeff(),0.);
    std::ofstream margins(stem+"_coverage.json");margins << std::setprecision(17) << "{\"path\":[";
    for (int j=0;j<39;++j) {if(j){margins << ',';}margins << w->rollout.coverage.path_lower[j];}
    margins << "],\"terminal\":[";for (int j=0;j<42;++j) {if(j){margins << ',';}margins << w->rollout.coverage.terminal_lower[j];}
    margins << "]}";
  }
}
