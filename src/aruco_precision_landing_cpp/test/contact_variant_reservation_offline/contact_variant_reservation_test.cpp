// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "contact_window_test_fixture.hpp"
#include "aruco_precision_landing_cpp/contact_candidate_reservation.hpp"
#include "frozen_variant_requests.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <gtest/gtest.h>
namespace aruco_precision_landing_cpp
{
namespace
{
ContactTerminalCandidateInput frozen_input(const FrozenVariantRequest & row)
{
  TerminalNominalState x;x.position_com_ned_m=Eigen::Map<const Eigen::Vector3d>(row.x.data());
  x.velocity_com_ned_mps=Eigen::Map<const Eigen::Vector3d>(row.x.data()+3);
  x.orientation_body_frd_to_ned={row.x[6],row.x[7],row.x[8],row.x[9]};
  TerminalNominalControl previous{row.previous[0],Eigen::Map<const Eigen::Vector3d>(row.previous.data()+1)};
  auto in=window_test::input(static_cast<TerminalOfflineScenarioId>(row.scene),x,previous,row.cycle,1).forecast;
  in.request.request_sequence=row.sequence;in.request.fixed_terminal_time_s=row.terminal;
  in.request.variant=static_cast<TerminalNmpcVariant>(row.variant);in.terminal_interval_begin_s=row.terminal;
  in.points.erase(std::remove_if(in.points.begin(),in.points.end(),[&](const auto & p){return p.time_s>row.terminal;}),in.points.end());
  in.extrapolate_reservation_increments=true;in.use_fixed_step_validated_refinement=true;in.use_fixed_step_nominal=true;
  in.initial.execution.previous_thrust_error_n=.001;in.initial.execution.previous_rate_error_radps=.0001;return in;
}
template<class V> void emit(std::ostream & f,const V & v)
{f<<'[';for(int k=0;k<static_cast<int>(v.size());++k){if(k){f<<',';}f<<v[k];}f<<']';}
void save_coverage(const std::string & stem,const ContactTerminalCandidateInput & in,const ContactCandidateRolloutResult & rollout)
{
  if(!rollout.plan||!rollout.coverage.valid){return;}
  ASSERT_FALSE(std::filesystem::exists(stem+"_coverage.json"));std::ofstream f(stem+"_coverage.json");f<<std::setprecision(17);
  ContactPredictionGuard guard(in.request.expected_epoch,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineKnownSynthetic);
  ASSERT_EQ(guard.ingest(in.packet,in.initial.now_s),ContactPredictionStatus::kAccepted);
  const auto row=[&](const ContactPredictionUse & use){
    const auto prepared=guard.prepare(use);if(!prepared.contact_input){throw std::runtime_error(prepared.reason);}
    const auto & x=*prepared.contact_input;Eigen::Matrix<double,90,1> out;
    out<<TerminalNominalModel::pack_state(x.state),TerminalNominalModel::pack_control(x.control),TerminalNominalModel::pack_control(x.previous_control),
      TerminalNominalModel::pack_deck_node(x.deck),TerminalNominalModel::pack_parameters(x.parameters),
      x.uav.position_m,x.uav.velocity_mps,x.uav.orientation_rad,x.uav.angular_velocity_radps,
      x.deck_error.position_m,x.deck_error.velocity_mps,x.deck_error.orientation_rad,x.deck_error.angular_velocity_radps,
      x.thrust_error_n,x.previous_thrust_error_n,x.previous_rate_error_radps,x.time_error_s,
      x.uav_motion.speed_mps,x.uav_motion.acceleration_mps2,x.uav_motion.angular_speed_radps,x.uav_motion.angular_acceleration_radps2,
      x.deck_motion.speed_mps,x.deck_motion.acceleration_mps2,x.deck_motion.angular_speed_radps,x.deck_motion.angular_acceleration_radps2;
    return out;
  };
  const auto use=[&](const ContactPredictionUse & u){emit(f,std::array<double,7>{double(u.point_index),u.now_s,u.execution_anchor_time_s,u.interval_begin_s,u.interval_end_s,u.relative_clock_error_s,u.contact_time_error_s});};
  f<<"{\"path\":";emit(f,rollout.coverage.path_lower);f<<",\"terminal\":";emit(f,rollout.coverage.terminal_lower);f<<",\"cells\":[";
  for(std::size_t k=0;k<rollout.plan->cells.size();++k){if(k){f<<',';}const auto & c=rollout.plan->cells[k];const auto & r=rollout.coverage.cells[k];
    f<<"{\"hold\":"<<c.hold_sequence<<",\"left_use\":";use(c.left);f<<",\"right_use\":";use(c.right);
    f<<",\"left\":";emit(f,row(c.left));f<<",\"right\":";emit(f,row(c.right));f<<",\"path\":";emit(f,r.path_lower);f<<",\"curvature\":";emit(f,r.curvature_mps2);
    f<<",\"duration\":"<<r.enclosing_duration_s<<",\"closure\":";emit(f,r.mean_closure_errors);f<<'}';}
  f<<"],\"terminal_use\":";use(rollout.plan->terminal);f<<",\"terminal_row\":";emit(f,row(rollout.plan->terminal));f<<"}\n";
}
void save(const FrozenVariantRequest & row,const ContactTerminalCandidateInput & in,ContactTerminalCandidate & binder,const ContactTerminalEvaluation & result)
{
  const auto & stem=row.stem;terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;
  terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
  if(binder.diagnostics()){terminal_nmpc_replay::write_result_json(stem+"_result.json",*binder.diagnostics());}
  ContactTerminalContext context{in.initial,row.terminal,in.thrust_error_n,in.rate_error_radps,row.sequence};
  const auto * witness=binder.view(context);if(witness){terminal_nmpc_replay::write_result_json(stem+"_witness.json",witness->solve);save_coverage(stem,in,witness->rollout);}
  ASSERT_FALSE(std::filesystem::exists(stem+"_evaluation.json"));std::ofstream f(stem+"_evaluation.json");f<<std::setprecision(17);
  f<<"{\"status\":"<<int(result.status)<<",\"reason\":"<<std::quoted(result.reason)<<",\"elapsed_s\":"<<result.elapsed_s<<",\"witness\":"<<(witness?"true":"false")<<",\"direct_plant_advances\":0}\n";
}
class FrozenVariantFirst : public testing::TestWithParam<int> {};
TEST_P(FrozenVariantFirst, OriginalSameRequestMustQualifyIndependently)
{
  const auto & row=frozen_variant_requests[frozen_first_indices[GetParam()]];auto in=frozen_input(row);
  ContactTerminalCandidate binder(window_test::synthetic_epoch());const auto original=TerminalNominalModel::pack_state(in.request.x0);
  const auto result=binder.evaluate(in);save(row,in,binder,result);
  EXPECT_EQ(TerminalNominalModel::pack_state(in.request.x0),original);
  ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->candidate);
  ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<row.stem<<": "<<result.reason;
  ContactTerminalContext context{in.initial,row.terminal,in.thrust_error_n,in.rate_error_radps,row.sequence};
  const auto * w=binder.view(context);ASSERT_TRUE(w);EXPECT_TRUE(w->rollout.coverage.valid);
  EXPECT_GT(w->rollout.coverage.path_lower.minCoeff(),0);EXPECT_GT(w->rollout.coverage.terminal_lower.minCoeff(),0);
}
INSTANTIATE_TEST_SUITE_P(AllFifteenOriginalFailures,FrozenVariantFirst,testing::Range(0,15));
class FrozenVariantAllRequests : public testing::TestWithParam<int> {};
TEST_P(FrozenVariantAllRequests, PreserveAllTwentyHorizonsAndRecordActualQualification)
{
  const auto & row=frozen_variant_requests[GetParam()];auto in=frozen_input(row);
  ContactTerminalCandidate binder(window_test::synthetic_epoch());const auto original=TerminalNominalModel::pack_state(in.request.x0);
  const auto result=binder.evaluate(in);save(row,in,binder,result);
  EXPECT_EQ(TerminalNominalModel::pack_state(in.request.x0),original);ASSERT_TRUE(binder.diagnostics());
  EXPECT_FALSE(binder.diagnostics()->candidate);
  EXPECT_TRUE(result.status==ContactTerminalStatus::kSolverRejected||result.status==ContactTerminalStatus::kCoverageRejected||result.status==ContactTerminalStatus::kBound)<<result.reason;
}
INSTANTIATE_TEST_SUITE_P(AllThreeHundredOriginalRequests,FrozenVariantAllRequests,testing::Range(0,300));
TEST(VariantReservationMapping, Generated36AndConstant37_38StayDistinctFromPhysicalOuter)
{
  auto p=TerminalNominalModel::synthetic_development_parameters();TerminalNominalState x;
  x.position_com_ned_m={.04,-.025,-.24};x.orientation_body_frd_to_ned=Eigen::Quaterniond(Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX()));
  TerminalNominalControl u{14.715,{.4,.1,0.}};TerminalDeckNode d;d.orientation_deck_up_to_ned={0.,1.,0.,0.};
  Eigen::Matrix<double,42,1> physical;ASSERT_TRUE(TerminalNominalModel::terminal_margins(x,u,d,p,&physical));
  ASSERT_LT(physical[37],0.);ASSERT_LT(physical[38],0.);auto f=std::ofstream("mapping_rows.jsonl");f<<std::setprecision(17);
  for(int v=0;v<4;++v){Eigen::Matrix<double,42,1> h;ASSERT_TRUE(TerminalNmpcSolver::variant_terminal_margins(x,u,d,p,static_cast<TerminalNmpcVariant>(v),&h));
    for(int j=0;j<42;++j){if(v==1&&j==36){continue;}if(v==3&&(j==37||j==38)){EXPECT_DOUBLE_EQ(h[j],1.);continue;}EXPECT_DOUBLE_EQ(h[j],physical[j]);}
    if(v==1){const Eigen::Vector3d e=d.orientation_deck_up_to_ned.toRotationMatrix().transpose()*(x.position_com_ned_m-d.position_ned_m);EXPECT_DOUBLE_EQ(h[36],1-e.head<2>().squaredNorm()/(.15*.15));}
    f<<"{\"variant\":"<<v<<",\"x\":";emit(f,TerminalNominalModel::pack_state(x));f<<",\"u\":";emit(f,TerminalNominalModel::pack_control(u));f<<",\"d\":";emit(f,TerminalNominalModel::pack_deck_node(d));
    f<<",\"p\":";emit(f,TerminalNominalModel::pack_parameters(p));f<<",\"physical\":";emit(f,physical);f<<",\"mapped\":";emit(f,h);f<<"}\n";}
  auto sentinel=Eigen::Matrix<double,42,1>::Constant(123.);Eigen::Matrix<double,42,1> h=sentinel;
  EXPECT_FALSE(TerminalNmpcSolver::variant_terminal_margins(x,u,d,p,static_cast<TerminalNmpcVariant>(9),&h));EXPECT_EQ(h,sentinel);
  EXPECT_FALSE(TerminalNmpcSolver::variant_terminal_margins(x,u,d,p,TerminalNmpcVariant::kFull,nullptr));
}
TEST(VariantReservationMapping, StaticFullAndZeroOrderHoldActualColdPrimalAreIdentical)
{
  auto row=frozen_variant_requests[frozen_first_indices[5]];ASSERT_EQ(row.scene,0);ASSERT_EQ(row.variant,2);
  auto predicted=frozen_input(row),full=predicted;full.request.variant=TerminalNmpcVariant::kFull;
  ContactTerminalCandidate a(window_test::synthetic_epoch()),b(window_test::synthetic_epoch());
  const auto fa=a.evaluate(full),fb=b.evaluate(predicted);ASSERT_EQ(fa.status,ContactTerminalStatus::kBound)<<fa.reason;ASSERT_EQ(fb.status,ContactTerminalStatus::kBound)<<fb.reason;
  ContactTerminalContext ca{full.initial,row.terminal,full.thrust_error_n,full.rate_error_radps,row.sequence},cb{predicted.initial,row.terminal,predicted.thrust_error_n,predicted.rate_error_radps,row.sequence};
  const auto * wa=a.view(ca);const auto * wb=b.view(cb);ASSERT_TRUE(wa);ASSERT_TRUE(wb);
  ASSERT_EQ(wa->solve.candidate->active_steps,wb->solve.candidate->active_steps);
  for(int k=0;k<=wa->solve.candidate->active_steps;++k){EXPECT_EQ(TerminalNominalModel::pack_state(wa->solve.candidate->z[k].state),TerminalNominalModel::pack_state(wb->solve.candidate->z[k].state));
    EXPECT_EQ(TerminalNominalModel::pack_control(wa->solve.candidate->z[k].previous_control),TerminalNominalModel::pack_control(wb->solve.candidate->z[k].previous_control));}
  for(int k=0;k<wa->solve.candidate->active_steps;++k){EXPECT_EQ(TerminalNominalModel::pack_control(wa->solve.candidate->u[k]),TerminalNominalModel::pack_control(wb->solve.candidate->u[k]));}
  terminal_nmpc_replay::write_result_json("static_full_comparison.json",wa->solve);terminal_nmpc_replay::write_result_json("static_zoh_comparison.json",wb->solve);
}
TEST(VariantReservationMapping, ActualEffectiveNodesAndNoAttDisabledBounds)
{
  for(int index:std::array<int,3>{0,7,10}){
    const auto & row=frozen_variant_requests[frozen_first_indices[index]];const auto in=frozen_input(row);TerminalNmpcSolver solver;
    const auto solve=solver.solve(in.request,true);ASSERT_TRUE(solve.candidate)<<solve.failure_reason;
    ContactPredictionGuard guard(in.request.expected_epoch,ContactPredictionClock::kSynthetic,ContactPredictionPurpose::kOfflineKnownSynthetic);ASSERT_EQ(guard.ingest(in.packet,in.initial.now_s),ContactPredictionStatus::kAccepted);
    ContactCandidateRolloutRequest r;r.initial=in.initial;r.points=in.points;r.terminal_interval_begin_s=row.terminal;const int n=solve.candidate->active_steps;
    for(int k=0;k<n;++k){r.holds.push_back({in.request.trajectory.epoch_origin_s+in.request.trajectory.node_times_s[k+1],solve.candidate->u[k],in.thrust_error_n,in.rate_error_radps});}
    const auto rollout=ContactCandidateRollout::build(guard,r);ASSERT_TRUE(rollout.plan);ASSERT_TRUE(rollout.coverage.valid);
    TerminalConstraintLowerBounds zero;const auto next=ContactCandidateReservation::advance(in.request,*solve.candidate,rollout,zero);ASSERT_TRUE(next);
    if(row.variant==3){EXPECT_DOUBLE_EQ(next->terminal[37],0.);EXPECT_DOUBLE_EQ(next->terminal[38],0.);auto bad=rollout;bad.coverage.terminal_lower[37]=-.1;bad.coverage.terminal_lower[38]=-.2;
      const auto rejected=ContactCandidateReservation::advance(in.request,*solve.candidate,bad,zero);ASSERT_TRUE(rejected);EXPECT_DOUBLE_EQ(rejected->terminal[37],0.);EXPECT_DOUBLE_EQ(rejected->terminal[38],0.);}
    const auto stem="formula_variant_"+std::to_string(row.variant);terminal_nmpc_replay::Snapshot snapshot;snapshot.request=in.request;
    terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);terminal_nmpc_replay::write_result_json(stem+"_result.json",solve);
    std::ofstream f(stem+"_formula.json");f<<std::setprecision(17);f<<"{\"cell_path\":[";
    for(std::size_t k=0;k<rollout.coverage.cells.size();++k){if(k){f<<',';}emit(f,rollout.coverage.cells[k].path_lower);}f<<"],\"terminal_lower\":";emit(f,rollout.coverage.terminal_lower);
    f<<",\"path_bounds\":[";for(int k=0;k<n;++k){if(k){f<<',';}emit(f,next->path[k]);}f<<"],\"terminal_bounds\":";emit(f,next->terminal);f<<"}\n";
  }
}

}  // namespace
}  // namespace aruco_precision_landing_cpp
