// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_variant_reservation_offline/contact_variant_reservation_test.cpp"

namespace aruco_precision_landing_cpp
{
// 专用构建在目标之前执行原策略，保持真实私有donor；普通构建没有此符号或开关。
bool contact_adjacent_reservation_repair_enabled_for_test = false;
bool contact_gap_floor_cold_scope_for_test = true;
namespace
{
/** @brief 仅精简成功前缀的重复矩阵；原对象、所有迭代/参数/lower与失败attempt不改。 */
TerminalSolveResult prefix_export(TerminalSolveResult result, bool dense)
{
  if (dense) {return result;}
  for (auto & a : result.attempts) {
    if (a.raw_status != 0) {continue;}
    a.cached_linearization = {}; a.cached_linearization.active_steps = a.active_steps;
    for (auto & e : a.curvature_events) {
      e.hessian_before.clear(); e.hessian_after.clear(); e.dynamics_a.clear(); e.dynamics_b.clear();
      e.reduced_before.clear(); e.reduced_after.clear();
    }
  }
  return result;
}
void save_lower(const std::string & name, const TerminalConstraintLowerBounds & lower, int n)
{
  std::ofstream f(name); f << std::setprecision(17) << "{\"path\":[";
  for (int k=0;k<n;++k) {if(k){f<<',';}emit(f,lower.path[k]);}
  f << "],\"terminal\":";emit(f,lower.terminal);f << "}\n";
}
class FrozenAdjacentReservation : public testing::TestWithParam<int> {};
TEST_P(FrozenAdjacentReservation, OriginalPrefixThenTargetMustBound)
{
  const int begin=adjacent_group_starts.at(GetParam()), target=adjacent_target_indices.at(GetParam());
  ContactTerminalCandidate binder(window_test::synthetic_epoch());
  std::optional<ContactTerminalContext> prior_context;
  contact_adjacent_reservation_repair_enabled_for_test=false;
  for(int i=begin;i<=target;++i) {
    const auto & row=frozen_variant_requests.at(i);auto in=frozen_input(row);in.use_cold_gap_reservation=true;
    const bool is_target=i==target;
    if(is_target) {
      ASSERT_TRUE(prior_context);const auto * donor=binder.view(*prior_context);ASSERT_TRUE(donor);
      terminal_nmpc_replay::Snapshot prior;prior.request=donor->request;
      terminal_nmpc_replay::write_snapshot_json("prior_"+row.stem+"_request.json",prior);
      terminal_nmpc_replay::write_result_json("prior_"+row.stem+"_witness.json",donor->solve);
      const auto cold=ContactCandidateReservation::cold_gap_seed(in.request,in.packet,in.initial.execution,in.thrust_error_n,in.rate_error_radps);
      ASSERT_TRUE(cold);save_lower(row.stem+"_cold_seed.json",*cold,TerminalNmpcSolver::active_horizon_steps(in.request));
    }
    contact_adjacent_reservation_repair_enabled_for_test=is_target;
    const auto state=TerminalNominalModel::pack_state(in.request.x0);
    const auto previous=TerminalNominalModel::pack_control(in.request.previous_control);
    const auto start=std::chrono::steady_clock::now();const auto e=binder.evaluate(in);
    const double complete=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    EXPECT_EQ(TerminalNominalModel::pack_state(in.request.x0),state);EXPECT_EQ(TerminalNominalModel::pack_control(in.request.previous_control),previous);
    const bool dense=is_target||i==begin||i==target-1||e.status!=ContactTerminalStatus::kBound;
    terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;
    terminal_nmpc_replay::write_snapshot_json(row.stem+"_request.json",snapshot);
    ASSERT_TRUE(binder.diagnostics());terminal_nmpc_replay::write_result_json(row.stem+"_result.json",prefix_export(*binder.diagnostics(),dense));
    ContactTerminalContext context{in.initial,row.terminal,in.thrust_error_n,in.rate_error_radps,row.sequence};
    const auto * witness=binder.view(context);
    if(witness) {
      terminal_nmpc_replay::write_result_json(row.stem+"_witness.json",prefix_export(witness->solve,dense));
      save_coverage(row.stem,in,witness->rollout);
    }
    std::ofstream f(row.stem+"_evaluation.json");f<<std::setprecision(17)<<"{\"status\":"<<int(e.status)<<",\"reason\":"<<std::quoted(e.reason)
      <<",\"elapsed_s\":"<<e.elapsed_s<<",\"complete_call_s\":"<<complete<<",\"witness\":"<<(witness?"true":"false")
      <<",\"target\":"<<(is_target?"true":"false")<<",\"repair_test_control\":"<<(is_target?"true":"false")<<",\"direct_plant_advances\":0}\n";
    std::ofstream retention(row.stem+"_retention.json");retention<<"{\"dense_matrices\":"<<(dense?"true":"false")<<",\"all_failures_full\":true}\n";
    for(const auto & a:binder.diagnostics()->attempts) {EXPECT_EQ(a.qp_conditional_prediction_correction,0);EXPECT_EQ(a.configured_max_iterations,100);}
    EXPECT_EQ(e.status,ContactTerminalStatus::kBound)<<row.stem<<": "<<e.reason;
    if(e.status!=ContactTerminalStatus::kBound) {ASSERT_TRUE(is_target);continue;}
    ASSERT_TRUE(witness);EXPECT_LE(complete,.05);EXPECT_GT(witness->rollout.coverage.path_lower.minCoeff(),0.);EXPECT_GT(witness->rollout.coverage.terminal_lower.minCoeff(),0.);
    prior_context=context;
  }
  contact_adjacent_reservation_repair_enabled_for_test=false;
}
INSTANTIATE_TEST_SUITE_P(OriginalTwo,FrozenAdjacentReservation,testing::Range(0,static_cast<int>(adjacent_group_starts.size())));
TEST(AdjacentReservationStrictGate, OriginalRejectedFinalIterateStaysRejected)
{
  ASSERT_EQ(frozen_rejected_iterates.size(),1u);
  for(const auto & r:frozen_rejected_iterates) {
    const auto & row=frozen_variant_requests.at(r.row);const auto in=frozen_input(row);TerminalNmpcCandidate candidate;
    candidate.active_steps=TerminalNmpcSolver::active_horizon_steps(in.request);
    ASSERT_EQ(r.z.size(),static_cast<std::size_t>(candidate.active_steps+1));ASSERT_EQ(r.u.size(),static_cast<std::size_t>(candidate.active_steps));
    for(int k=0;k<=candidate.active_steps;++k) {
      const auto & z=r.z[k];auto & x=candidate.z[k].state;x.position_com_ned_m=Eigen::Map<const Eigen::Vector3d>(z.data());x.velocity_com_ned_mps=Eigen::Map<const Eigen::Vector3d>(z.data()+3);
      x.orientation_body_frd_to_ned={z[6],z[7],z[8],z[9]};candidate.z[k].previous_control={z[10],Eigen::Map<const Eigen::Vector3d>(z.data()+11)};
      if(k<candidate.active_steps) {candidate.u[k]={r.u[k][0],Eigen::Map<const Eigen::Vector3d>(r.u[k].data()+1)};}
    }
    const auto checked=TerminalNmpcSolver::validate_candidate_evidence(in.request,candidate,0,r.kkt,r.elapsed);
    EXPECT_FALSE(checked.candidate);EXPECT_EQ(checked.failure_reason,"candidate contains raw negative support gap");EXPECT_LT(checked.minimum_raw_gap_m,0.);EXPECT_GT(checked.negative_raw_gap_count,0);
    std::ofstream f("original_rejected_"+row.stem+".json");f<<std::setprecision(17)<<"{\"explicit_untrusted_stored_iterate\":true,\"solver_called\":false,\"candidate\":"<<(checked.candidate?"true":"false")
      <<",\"minimum_raw_gap_m\":"<<checked.minimum_raw_gap_m<<",\"negative_raw_gap_count\":"<<checked.negative_raw_gap_count<<",\"reason\":"<<std::quoted(checked.failure_reason)<<"}\n";
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
