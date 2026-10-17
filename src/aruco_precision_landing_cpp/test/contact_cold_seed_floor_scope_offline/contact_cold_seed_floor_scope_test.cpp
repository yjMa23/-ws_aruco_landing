// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_variant_reservation_offline/contact_variant_reservation_test.cpp"

namespace aruco_precision_landing_cpp
{
// 专用诊断保留真实旧前缀；普通构建不暴露这两个符号或生产参数。
bool contact_adjacent_reservation_repair_enabled_for_test = true;
bool contact_gap_floor_cold_scope_for_test = false;
namespace
{
class ColdSeedFloorScope : public testing::TestWithParam<int> {};
TEST_P(ColdSeedFloorScope, OriginalPrefixThenTargetMustBound)
{
  const int begin=adjacent_group_starts.at(GetParam()),target=adjacent_target_indices.at(GetParam());
  ContactTerminalCandidate binder(window_test::synthetic_epoch());
  for(int i=begin;i<=target;++i) {
    const auto & row=frozen_variant_requests.at(i);auto in=frozen_input(row);in.use_cold_gap_reservation=true;
    const bool is_target=i==target;contact_gap_floor_cold_scope_for_test=is_target;
    const auto before=TerminalNominalModel::pack_state(in.request.x0);
    const auto previous=TerminalNominalModel::pack_control(in.request.previous_control);
    if(is_target) {
      const auto cold=ContactCandidateReservation::cold_gap_seed(in.request,in.packet,in.initial.execution,in.thrust_error_n,in.rate_error_radps);
      ASSERT_TRUE(cold);std::ofstream f(row.stem+"_cold_seed.json");f<<std::setprecision(17)<<"{\"path\":[";
      const int n=TerminalNmpcSolver::active_horizon_steps(in.request);
      for(int k=0;k<n;++k) {if(k){f<<',';}emit(f,cold->path[k]);}
      f<<"],\"terminal\":";emit(f,cold->terminal);
      const auto & a=in.initial.execution.uav;const auto & u=in.initial.execution.uav_motion;const auto & d=in.packet.deck_motion;
      f<<",\"uav\":";emit(f,std::array<double,4>{a.position_m,a.velocity_mps,a.orientation_rad,a.angular_velocity_radps});
      f<<",\"uav_motion\":";emit(f,std::array<double,4>{u.speed_mps,u.acceleration_mps2,u.angular_speed_radps,u.angular_acceleration_radps2});
      f<<",\"deck_motion\":";emit(f,std::array<double,4>{d.speed_mps,d.acceleration_mps2,d.angular_speed_radps,d.angular_acceleration_radps2});
      f<<",\"thrust_error\":"<<in.thrust_error_n<<",\"rate_error\":"<<in.rate_error_radps<<"}\n";
    }
    const auto start=std::chrono::steady_clock::now();const auto e=binder.evaluate(in);
    const double complete=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    EXPECT_EQ(TerminalNominalModel::pack_state(in.request.x0),before);
    EXPECT_EQ(TerminalNominalModel::pack_control(in.request.previous_control),previous);
    terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;
    terminal_nmpc_replay::write_snapshot_json(row.stem+"_request.json",snapshot);
    ASSERT_TRUE(binder.diagnostics());terminal_nmpc_replay::write_result_json(row.stem+"_result.json",*binder.diagnostics());
    ContactTerminalContext context{in.initial,row.terminal,in.thrust_error_n,in.rate_error_radps,row.sequence};
    const auto * witness=binder.view(context);
    if(witness) {terminal_nmpc_replay::write_result_json(row.stem+"_witness.json",witness->solve);save_coverage(row.stem,in,witness->rollout);}
    std::ofstream f(row.stem+"_evaluation.json");f<<std::setprecision(17)<<"{\"status\":"<<int(e.status)<<",\"reason\":"<<std::quoted(e.reason)
      <<",\"elapsed_s\":"<<e.elapsed_s<<",\"complete_call_s\":"<<complete<<",\"target\":"<<(is_target?"true":"false")
      <<",\"scope_fix_test_control\":"<<(is_target?"true":"false")<<",\"witness\":"<<(witness?"true":"false")<<",\"direct_plant_advances\":0}\n";
    for(const auto & a:binder.diagnostics()->attempts) {EXPECT_EQ(a.qp_conditional_prediction_correction,0);EXPECT_EQ(a.configured_max_iterations,100);}
    if(!is_target) {EXPECT_EQ(e.status,ContactTerminalStatus::kSolverRejected);EXPECT_FALSE(witness);continue;}
    EXPECT_EQ(e.status,ContactTerminalStatus::kBound)<<row.stem<<": "<<e.reason;
    if(e.status!=ContactTerminalStatus::kBound) {continue;}
    ASSERT_TRUE(witness);EXPECT_LE(complete,.05);EXPECT_EQ(witness->solve.raw_backend_status,0);
    EXPECT_GE(witness->solve.minimum_raw_gap_m,0.);EXPECT_EQ(witness->solve.negative_raw_gap_count,0);
    EXPECT_GT(witness->rollout.coverage.path_lower.minCoeff(),0.);EXPECT_GT(witness->rollout.coverage.terminal_lower.minCoeff(),0.);
  }
  contact_gap_floor_cold_scope_for_test=false;
}
INSTANTIATE_TEST_SUITE_P(OriginalHeave,ColdSeedFloorScope,testing::Range(0,static_cast<int>(adjacent_group_starts.size())));
}  // namespace
}  // namespace aruco_precision_landing_cpp
