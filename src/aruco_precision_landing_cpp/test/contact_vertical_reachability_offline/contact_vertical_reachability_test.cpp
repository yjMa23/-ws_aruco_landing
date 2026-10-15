// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "contact_window_test_fixture.hpp"
#include "terminal_nmpc_snapshot.hpp"
using namespace aruco_precision_landing_cpp;
#include "frozen_vertical_requests.hpp"

TEST(VerticalReachability, OriginalSixRequestsAreNotExcludedByTheSphere)
{
  for (const auto & row : frozen_vertical_requests()) {
    const auto & r=row.request;ASSERT_EQ(TerminalNominalModel::pack_parameters(r.parameters),(Eigen::Map<const Eigen::Matrix<double,33,1>>(frozen_vertical_physical.data())));
    auto in=window_test::input(TerminalOfflineScenarioId::kRollPitch,r.x0,r.previous_control,271,1).forecast;
    const int n=TerminalNmpcSolver::active_horizon_steps(r);ASSERT_EQ(r.initial_node_index,0U);
    for (std::size_t j=0;j<r.trajectory.nodes.size();++j) {
      EXPECT_EQ(TerminalNominalModel::pack_deck_node(r.trajectory.nodes[j]),TerminalNominalModel::pack_deck_node(in.request.trajectory.nodes[j]));
    }
    auto terminal=in.initial.execution;terminal.deck=r.trajectory.nodes.at(n);
    const auto old=ContactTerminalCandidate::screen(in.initial.execution,terminal,n*.05);
    ASSERT_TRUE(old.valid);EXPECT_TRUE(old.not_excluded);EXPECT_LT(old.separation_lower_m,0.);
    const std::string stem="original_"+row.name;ASSERT_FALSE(std::filesystem::exists(stem+"_request.json"));
    terminal_nmpc_replay::Snapshot snapshot;snapshot.request=r;terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
    std::ofstream out(stem+"_sphere.json");out<<std::setprecision(17)<<"{\"n\":"<<n<<",\"radius\":"<<old.radius_upper_m<<",\"separation\":"<<old.separation_lower_m<<",\"not_excluded\":true}";
  }
}

TEST(VerticalReachability, OriginalSixAreExcludedWithoutBackendOrChangedInputs)
{
  for (const auto & row : frozen_vertical_requests()) {
    const auto & r=row.request;const int n=TerminalNmpcSolver::active_horizon_steps(r);
    auto in=window_test::input(TerminalOfflineScenarioId::kRollPitch,r.x0,r.previous_control,271,1).forecast;
    in.request=r;in.terminal_interval_begin_s=*r.fixed_terminal_time_s;
    in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[&](const auto & point){return point.time_s>*r.fixed_terminal_time_s;}),in.points.end());
    in.use_fixed_step_nominal=in.use_fixed_step_validated_refinement=in.reserve_constraint_margins=true;
    ContactPredictionGuard guard(r.expected_epoch,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineKnownSynthetic);
    ASSERT_EQ(guard.ingest(in.packet,r.request_time_s),ContactPredictionStatus::kAccepted);
    auto use=in.initial;use.point_index=in.points.back().point_index;use.execution_anchor_time_s=*r.fixed_terminal_time_s;
    use.interval_begin_s=use.interval_end_s=*r.fixed_terminal_time_s;
    const auto prepared=guard.prepare(use);ASSERT_TRUE(prepared.contact_input)<<prepared.reason;
    const auto bound=ContactTerminalCandidate::screen_vertical(in.initial.execution,*prepared.contact_input,n);
    ASSERT_TRUE(bound.valid);ASSERT_TRUE(bound.applicable);EXPECT_FALSE(bound.not_excluded);EXPECT_GT(bound.separation_lower_m,.007);
    ContactTerminalCandidate candidate(r.expected_epoch);const auto result=candidate.evaluate(in);
    EXPECT_EQ(result.status,ContactTerminalStatus::kUnreachable)<<result.reason;EXPECT_FALSE(candidate.diagnostics());
    EXPECT_EQ(result.vertical_reachability.separation_lower_m,bound.separation_lower_m);
    const std::string stem="vertical_"+row.name;ASSERT_FALSE(std::filesystem::exists(stem+"_request.json"));
    terminal_nmpc_replay::Snapshot snapshot;snapshot.request=r;terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
    std::ofstream out(stem+"_bound.json");out<<std::setprecision(17)<<"{\"n\":"<<n<<",\"required\":"<<bound.required_position_lower_m
      <<",\"terminal_velocity\":"<<bound.terminal_velocity_upper_mps<<",\"reachable\":"<<bound.reachable_position_upper_m
      <<",\"separation\":"<<bound.separation_lower_m<<",\"velocity_separation\":"<<bound.velocity_separation_lower_mps
      <<",\"backend_calls\":0,\"commands\":0,\"plant_advances\":0,\"candidate_elapsed_s\":"<<result.elapsed_s<<"}";
  }
}

TEST(VerticalReachability, HoverWideBallsAndUnsupportedDomainsDoNotExclude)
{
  auto a=window_test::input(TerminalOfflineScenarioId::kStatic,TerminalNominalState{},TerminalNominalControl{14.715,Eigen::Vector3d::Zero()},0,1).forecast.initial.execution;
  const auto & p=a.parameters;a.state.position_com_ned_m={.02,-.01,-.202};a.state.velocity_com_ned_mps.setZero();auto b=a;
  for(int n=1;n<=20;++n){const auto r=ContactTerminalCandidate::screen_vertical(a,b,n);ASSERT_TRUE(r.valid);EXPECT_TRUE(r.not_excluded);}
  a.state.position_com_ned_m.z()=-.48;const auto base=ContactTerminalCandidate::screen_vertical(a,b,6);ASSERT_TRUE(base.applicable);
  for(int channel=0;channel<6;++channel){auto aa=a,bb=b;
    if(channel==0){aa.uav.position_m+=.01;}if(channel==1){aa.uav.velocity_mps+=.01;}if(channel==2){bb.deck_error.position_m+=.01;}
    if(channel==3){bb.deck_error.velocity_mps+=.01;}if(channel==4){bb.deck_error.orientation_rad+=.01;}if(channel==5){bb.deck_error.angular_velocity_radps+=.01;}
    const auto wide=ContactTerminalCandidate::screen_vertical(aa,bb,6);ASSERT_TRUE(wide.valid);EXPECT_LE(wide.separation_lower_m,base.separation_lower_m);
  }
  b.time_error_s=.01;auto r=ContactTerminalCandidate::screen_vertical(a,b,6);EXPECT_TRUE(r.valid);EXPECT_FALSE(r.applicable);EXPECT_TRUE(r.not_excluded);
  b.time_error_s=0;a.state.orientation_body_frd_to_ned=Eigen::Quaterniond(Eigen::AngleAxisd(3.,Eigen::Vector3d::UnitX()));
  r=ContactTerminalCandidate::screen_vertical(a,b,6);EXPECT_TRUE(r.valid);EXPECT_FALSE(r.applicable);EXPECT_TRUE(r.not_excluded);
}

TEST(VerticalReachability, InvalidAndVelocityEmptyCasesKeepDistinctProofs)
{
  auto a=window_test::input(TerminalOfflineScenarioId::kStatic,TerminalNominalState{},TerminalNominalControl{14.715,Eigen::Vector3d::Zero()},0,1).forecast.initial.execution;auto b=a;
  EXPECT_FALSE(ContactTerminalCandidate::screen_vertical(a,b,0).valid);a.uav.position_m=NAN;EXPECT_FALSE(ContactTerminalCandidate::screen_vertical(a,b,1).valid);
  a.uav.position_m=.0001;a.state.velocity_com_ned_mps.z()=50;auto r=ContactTerminalCandidate::screen_vertical(a,b,1);
  ASSERT_TRUE(r.valid);ASSERT_TRUE(r.applicable);EXPECT_FALSE(r.not_excluded);EXPECT_GT(r.velocity_separation_lower_mps,40);EXPECT_TRUE(std::isnan(r.reachable_position_upper_m));
}

TEST(VerticalReachability, ShiftedReferenceDomainBoundaryAndOverflowAreExplicit)
{
  auto a=window_test::input(TerminalOfflineScenarioId::kStatic,TerminalNominalState{},TerminalNominalControl{14.715,Eigen::Vector3d::Zero()},0,1).forecast.initial.execution;
  a.state.position_com_ned_m.z()=-.202;a.parameters.r_bc_body_m.x()=.02;auto b=a;
  auto r=ContactTerminalCandidate::screen_vertical(a,b,1);
  ASSERT_TRUE(r.valid);ASSERT_TRUE(r.applicable);EXPECT_TRUE(r.not_excluded);
  const double boundary=1.-1.5*std::sqrt(3.)*.05;
  a.uav.orientation_rad=boundary-1e-10;
  EXPECT_TRUE(ContactTerminalCandidate::screen_vertical(a,b,1).applicable);
  a.uav.orientation_rad=boundary+1e-10;
  r=ContactTerminalCandidate::screen_vertical(a,b,1);
  EXPECT_TRUE(r.valid);EXPECT_FALSE(r.applicable);EXPECT_TRUE(r.not_excluded);
  a.uav.orientation_rad=0;a.parameters.mass_kg=3e-308;b.parameters=a.parameters;
  ASSERT_TRUE(TerminalNominalModel::validate_parameters(a.parameters));
  r=ContactTerminalCandidate::screen_vertical(a,b,6);
  EXPECT_FALSE(r.valid);EXPECT_TRUE(r.not_excluded);EXPECT_TRUE(std::isnan(r.separation_lower_m));
}
