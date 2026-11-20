// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <cfenv>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <random>
#include "aruco_precision_landing_cpp/contact_terminal_candidate.hpp"
#include "terminal_nmpc_snapshot.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
void exclusive(const std::string & name)
{
  if (std::filesystem::exists(name)) {throw std::runtime_error("refuse existing evidence: " + name);}
}
template<class T> void array(std::ostream & o, const T & a)
{
  o << '['; for (int j = 0; j < a.size(); ++j) {if (j) {o << ',';} o << a(j);} o << ']';
}
ContactTerminalCandidateInput input(TerminalOfflineScenarioId id, std::uint64_t generation = 1, int n = 20)
{
  const auto c = TerminalNmpcClosedLoop::reference_scenario(id); ContactTerminalCandidateInput in;
  in.request = terminal_nmpc_replay::make_request(c, c.initial_state, c.initial_previous_control, 0);
  auto & r = in.request; r.fixed_terminal_time_s = r.trajectory.epoch_origin_s + r.trajectory.node_times_s[n];
  auto & p = in.packet; p.clock = ContactPredictionClock::kSynthetic; p.position_frame = ContactPredictionFrame::kLocalNed;
  p.epoch = r.expected_epoch; p.sequence = r.request_sequence; p.prediction_valid = true;
  p.origin_time_s = p.observation_time_s = p.publish_time_s = p.receive_time_s = r.trajectory.source_time_s;
  p.maximum_observation_age_s = p.maximum_transport_age_s = .25;
  p.artifact_id = r.trajectory.provenance; p.artifact_sha256 = std::string(64, 'b'); p.deck_motion = {id == TerminalOfflineScenarioId::kInfeasible ? 40.0 : 5.0, 2, 3, 1};
  for (auto & channel : p.channels) {channel = {ContactPredictionScope::kKnownSyntheticDeterministic, 1};}
  for (int k = 0; k <= 10*n; ++k) {
    const int hold = k == 10*n ? n-1 : k/10; const int slice = k == 10*n ? 10 : k%10;
    const double left = r.trajectory.epoch_origin_s + r.trajectory.node_times_s[hold];
    const double right = r.trajectory.epoch_origin_s + r.trajectory.node_times_s[hold+1];
    const double t = slice == 10 ? right : left + (right-left)*slice/10;
    TerminalDeckNode d = TerminalSyntheticDeckTrajectory::generate(c.deck, t-r.trajectory.epoch_origin_s,
      r.expected_epoch, r.trajectory.epoch_origin_s, r.trajectory.provenance).nodes.front();
    if (k%10 == 0) {d = r.trajectory.nodes[k/10];}
    ContactPredictionPoint point; auto & m = point.mean;
    m.relative_time_s = t - p.origin_time_s; m.position_ned_m = d.position_ned_m; m.velocity_ned_mps = d.velocity_ned_mps;
    m.orientation_deck_to_ned = d.orientation_deck_up_to_ned;
    m.angular_velocity_ned_radps = d.orientation_deck_up_to_ned.toRotationMatrix()*d.angular_velocity_deck_radps;
    point.required_channels = 15; p.points.push_back(point); in.points.push_back({t, static_cast<std::size_t>(k)});
  }
  auto & a = in.initial; a.clock = p.clock; a.epoch = p.epoch; a.expected_generation = generation; a.source_sequence = p.sequence;
  a.now_s = a.execution_anchor_time_s = a.interval_begin_s = a.interval_end_s = r.request_time_s;
  a.execution.state = r.x0; a.execution.previous_control = r.previous_control; a.execution.control = r.previous_control;
  a.execution.parameters = r.parameters; a.execution.uav_motion = {5, 20, 3, 4};
  in.terminal_interval_begin_s = *r.fixed_terminal_time_s; return in;
}
ContactTerminalContext context(const ContactTerminalCandidateInput & in)
{
  return {in.initial, *in.request.fixed_terminal_time_s, in.thrust_error_n, in.rate_error_radps, in.request.request_sequence};
}
void sequence(ContactTerminalCandidateInput & in, std::uint64_t seq)
{
  in.request.request_sequence = in.packet.sequence = in.initial.source_sequence = seq;
}
void small(ContactTerminalCandidateInput & in, double scale = 1)
{
  in.initial.execution.uav = {.0001*scale,.0001*scale,.0001*scale,.0001*scale};
  in.thrust_error_n = .001*scale; in.rate_error_radps = .0001*scale;
  for (auto & p : in.packet.points) {p.error = {.0001*scale,.0001*scale,.0001*scale,.0001*scale};}
}
void save(const std::string & name, ContactTerminalCandidate & planner,
  const ContactTerminalCandidateInput & in, const ContactTerminalEvaluation & r)
{
  exclusive(name+"_binding.json"); exclusive(name+"_request.json"); exclusive(name+"_result.json");
  terminal_nmpc_replay::Snapshot s; s.request = in.request; s.initialization_available = false;
  terminal_nmpc_replay::write_snapshot_json(name+"_request.json",s);
  const auto * w = planner.view(context(in));
  if (w) {terminal_nmpc_replay::write_result_json(name+"_result.json", w->solve);}
  else if (planner.diagnostics()) {terminal_nmpc_replay::write_result_json(name+"_result.json", *planner.diagnostics());}
  std::ofstream o(name+"_binding.json"); o << std::setprecision(17);
  o << "{\"status\":" << static_cast<int>(r.status) << ",\"has_witness\":" << (w?"true":"false") <<
    ",\"epoch\":" << in.initial.epoch << ",\"generation\":" << planner.generation() << ",\"sequence\":" << in.initial.source_sequence << ",\"request_sequence\":" << in.request.request_sequence << ",\"reason\":" << std::quoted(r.reason) <<
    ",\"T\":" << *in.request.fixed_terminal_time_s << ",\"whole_elapsed_s\":" << r.elapsed_s <<
    ",\"runtime_qualified\":false,\"formal_roundoff_qualified\":false,\"commands\":0,\"plant_advances\":0";
  if (r.reachability.valid) {o << ",\"reach_radius\":" << r.reachability.radius_upper_m << ",\"reach_separation\":" << r.reachability.separation_lower_m;}
  if (r.vertical_reachability.applicable && std::isfinite(r.vertical_reachability.separation_lower_m)) {
    o << ",\"vertical_required\":" << r.vertical_reachability.required_position_lower_m
      << ",\"vertical_reachable\":" << r.vertical_reachability.reachable_position_upper_m
      << ",\"vertical_terminal_velocity\":" << r.vertical_reachability.terminal_velocity_upper_mps
      << ",\"vertical_separation\":" << r.vertical_reachability.separation_lower_m;
  }
  if (w) {
    o << ",\"path\":"; array(o,w->rollout.coverage.path_lower); o << ",\"terminal\":"; array(o,w->rollout.coverage.terminal_lower);
    o << ",\"plan_begin\":" << w->rollout.plan->begin_s << ",\"plan_end\":" << w->rollout.plan->end_s;
    o << ",\"cells\":" << w->rollout.plan->cells.size() << ",\"first_previous\":";
    array(o,TerminalNominalModel::pack_control(w->rollout.plan->entry_control));
    o << ",\"controls\":[";
    for (int k = 0; k < w->solve.active_steps; ++k) {if(k){o<<',';} array(o,TerminalNominalModel::pack_control(w->solve.candidate->u[k]));} o << ']';
  }
  auto scene=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  for(int id=0;id<6;++id){const auto candidate=TerminalNmpcClosedLoop::reference_scenario(static_cast<TerminalOfflineScenarioId>(id));
    if(candidate.name==in.request.trajectory.provenance){scene=candidate;break;}}
  const auto & dp=scene.deck; Eigen::Matrix<double,16,1> cfg;cfg << static_cast<int>(dp.motion),dp.origin_ned_m,dp.translation_velocity_ned_mps,
    dp.heave_amplitude_m,dp.heave_angular_frequency_radps,dp.heave_phase_rad,dp.roll_amplitude_rad,dp.roll_angular_frequency_radps,dp.roll_phase_rad,
    dp.pitch_amplitude_rad,dp.pitch_angular_frequency_radps,dp.pitch_phase_rad;
  o << ",\"config\":";array(o,cfg); o << ",\"deck_motion\":";Eigen::Vector4d dm;dm << in.packet.deck_motion.speed_mps,in.packet.deck_motion.acceleration_mps2,in.packet.deck_motion.angular_speed_radps,in.packet.deck_motion.angular_acceleration_radps2;array(o,dm);
  o << ",\"uav_motion\":";Eigen::Vector4d um;um << in.initial.execution.uav_motion.speed_mps,in.initial.execution.uav_motion.acceleration_mps2,in.initial.execution.uav_motion.angular_speed_radps,in.initial.execution.uav_motion.angular_acceleration_radps2;array(o,um);
  o << ",\"uav_ball\":";Eigen::Vector4d ub;ub << in.initial.execution.uav.position_m,in.initial.execution.uav.velocity_mps,in.initial.execution.uav.orientation_rad,in.initial.execution.uav.angular_velocity_radps;array(o,ub);
  o << ",\"held_error\":[" << in.thrust_error_n << ',' << in.rate_error_radps << ']';
  o << ",\"source\":[";
  for (std::size_t k=0;k<in.packet.points.size();++k) {if(k){o<<',';} const auto & p=in.packet.points[k];
    Eigen::Matrix<double,19,1> row; row << in.packet.origin_time_s+p.mean.relative_time_s, p.mean.relative_time_s,p.mean.position_ned_m,p.mean.velocity_ned_mps,
      p.mean.orientation_deck_to_ned.w(),p.mean.orientation_deck_to_ned.x(),p.mean.orientation_deck_to_ned.y(),p.mean.orientation_deck_to_ned.z(),
      p.mean.angular_velocity_ned_radps,p.error.position_ned_m,p.error.velocity_ned_mps,p.error.orientation_rad,p.error.angular_velocity_ned_radps;
    array(o,row);
  } o << "]}\n";
}
void no_payload(ContactTerminalCandidate & p, const ContactTerminalCandidateInput & in)
{
  EXPECT_EQ(p.view(context(in)), nullptr); if(p.diagnostics()){EXPECT_FALSE(p.diagnostics()->candidate);}
}
TEST(ContactTerminalCandidate, FiveActualScenesBindFullPathsAndNoCommands)
{
  for (const auto id : {TerminalOfflineScenarioId::kStatic,TerminalOfflineScenarioId::kTranslation,TerminalOfflineScenarioId::kHeave,
    TerminalOfflineScenarioId::kRollPitch,TerminalOfflineScenarioId::kCombined})
  {
    auto in=input(id); small(in); ContactTerminalCandidate p(in.request.expected_epoch);
    const auto r=p.evaluate(in); save("scene_"+std::to_string(static_cast<int>(id)),p,in,r);
    ASSERT_EQ(r.status,ContactTerminalStatus::kBound)<<r.reason; const auto *w=p.view(context(in)); ASSERT_NE(w,nullptr);
    EXPECT_TRUE(w->solve.solver_called); EXPECT_EQ(w->solve.raw_backend_status,0); EXPECT_LE(w->solve.kkt_residual_max,1e-7);
    EXPECT_EQ(w->request.request_sequence,w->packet.sequence); EXPECT_EQ(w->terminal_time_s,*w->request.fixed_terminal_time_s);
    EXPECT_EQ(w->rollout.plan->cells.size(),200U); EXPECT_TRUE(w->rollout.coverage.path_feasible); EXPECT_TRUE(w->rollout.coverage.terminal_feasible);
    EXPECT_FALSE(w->rollout.coverage.runtime_qualified); EXPECT_FALSE(w->rollout.coverage.formal_roundoff_qualified);
    EXPECT_FALSE(p.diagnostics()->candidate); EXPECT_LE(r.elapsed_s,1);
    for(int k=0;k<20;++k) {EXPECT_EQ(w->rollout.plan->cells[k*10].left.execution.control.collective_thrust_n,w->solve.candidate->u[k].collective_thrust_n);}
  }
}
TEST(ContactTerminalCandidate, OriginalInfeasibleIsExcludedWithoutBackendOrPlant)
{
  auto in=input(TerminalOfflineScenarioId::kInfeasible); ContactTerminalCandidate p(in.request.expected_epoch);
  const auto r=p.evaluate(in); save("infeasible",p,in,r); EXPECT_EQ(r.status,ContactTerminalStatus::kUnreachable)<<r.reason;
  EXPECT_TRUE(r.reachability.valid); EXPECT_GT(r.reachability.separation_lower_m,0); EXPECT_FALSE(p.diagnostics()); no_payload(p,in);
}
TEST(ContactTerminalCandidate, IdentityStatePhysicsAndReferenceMismatchRejectBeforeBackend)
{
  for(int j=0;j<16;++j) {auto in=input(TerminalOfflineScenarioId::kStatic); ContactTerminalCandidate p(in.request.expected_epoch);
    if(j==0){++in.packet.epoch;} if(j==1){++in.packet.sequence;} if(j==2){++in.initial.source_sequence;}
    if(j==3){++in.initial.expected_generation;} if(j==4){in.initial.clock=ContactPredictionClock::kRos;}
    if(j==5){in.packet.artifact_id+="x";} if(j==6){in.packet.origin_time_s-=.001;}
    if(j==7){in.initial.execution.state.position_com_ned_m.x()+=.001;} if(j==8){in.initial.execution.previous_control.collective_thrust_n+=.001;}
    if(j==9){in.initial.execution.parameters.r_bg_body_m.x()+=.001;} if(j==10){in.initial.now_s+=.001;}
    if(j==11){in.request.trajectory.nodes[1].desired_contact_position_deck_m.x()=.001;}
    if(j==12){in.request.trajectory.nodes[1].desired_contact_velocity_deck_mps.x()=.001;}
    if(j==13){in.request.fixed_terminal_time_s.reset();} if(j==14){in.packet.position_frame=ContactPredictionFrame::kFrozenUavBodyOriginNed;}
    if(j==15){in.request.fixed_terminal_time_s=*in.request.fixed_terminal_time_s+.001;}
    EXPECT_NE(p.evaluate(in).status,ContactTerminalStatus::kBound); EXPECT_FALSE(p.diagnostics());
    if(in.request.fixed_terminal_time_s){no_payload(p,in);}
  }
}
TEST(ContactTerminalCandidate, ExactSourceMeanAndAbsoluteTimeCannotUsePositiveTolerance)
{
  for(int j=0;j<7;++j){auto in=input(TerminalOfflineScenarioId::kCombined); ContactTerminalCandidate p(in.request.expected_epoch);
    auto &m=in.packet.points[10].mean;
    if(j==0){m.position_ned_m.x()=std::nextafter(m.position_ned_m.x(),INFINITY);}
    if(j==1){m.velocity_ned_mps.x()=std::nextafter(m.velocity_ned_mps.x(),INFINITY);}
    if(j==2){m.orientation_deck_to_ned.coeffs().x()=std::nextafter(m.orientation_deck_to_ned.x(),INFINITY);}
    if(j==3){m.angular_velocity_ned_radps.x()=std::nextafter(m.angular_velocity_ned_radps.x(),INFINITY);}
    if(j==4){in.points[10].time_s=std::nextafter(in.points[10].time_s,INFINITY);}
    if(j==5){m.relative_time_s+=1e-8;} if(j==6){in.points.erase(in.points.begin()+10);}
    const auto r=p.evaluate(in); EXPECT_NE(r.status,ContactTerminalStatus::kBound)<<j; EXPECT_FALSE(p.diagnostics());no_payload(p,in);
  }
}
TEST(ContactTerminalCandidate, OriginalConservativeRollInputAndExactQuaternionSignRemainRejected)
{
  for(int sign=0;sign<2;++sign){auto in=input(TerminalOfflineScenarioId::kRollPitch);small(in);
    in.packet.deck_motion={40,20,3,4};in.initial.execution.uav_motion={40,35,3,4};
    if(sign){for(auto &q:in.packet.points){q.mean.orientation_deck_to_ned.coeffs()*=-1;}}
    ContactTerminalCandidate p(in.request.expected_epoch);const auto r=p.evaluate(in);
    save("original_conservative_roll_"+std::to_string(sign),p,in,r);
    EXPECT_EQ(r.status,ContactTerminalStatus::kCoverageRejected)<<r.reason;
    ASSERT_TRUE(p.diagnostics());EXPECT_EQ(p.diagnostics()->raw_backend_status,0);no_payload(p,in);
  }
}
TEST(ContactTerminalCandidate, QuaternionExactSignIsSameSource)
{
  auto in=input(TerminalOfflineScenarioId::kRollPitch);small(in);for(auto &q:in.packet.points){q.mean.orientation_deck_to_ned.coeffs()*=-1;}
  ContactTerminalCandidate p(in.request.expected_epoch);const auto r=p.evaluate(in);EXPECT_EQ(r.status,ContactTerminalStatus::kBound)<<r.reason;
}
TEST(ContactTerminalCandidate, ViewRequiresCurrentFeedbackAndFullIdentityAndRevokesOldWitness)
{
  for(int j=0;j<10;++j){auto in=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate p(in.request.expected_epoch);
    ASSERT_EQ(p.evaluate(in).status,ContactTerminalStatus::kBound);auto c=context(in);
    if(j==0){++c.initial.epoch;}if(j==1){++c.initial.expected_generation;}if(j==2){++c.initial.source_sequence;}if(j==3){c.initial.clock=ContactPredictionClock::kRos;}
    if(j==4){c.initial.now_s=std::nextafter(c.initial.now_s,INFINITY);}if(j==5){c.initial.now_s-=.001;}if(j==6){c.initial.now_s=NAN;}
    if(j==7){c.terminal_time_s+=.05;}if(j==8){c.initial.execution.previous_control.collective_thrust_n+=.0001;}if(j==9){c.initial.execution.state.velocity_com_ned_mps.x()+=.0001;}
    EXPECT_EQ(p.view(c),nullptr);EXPECT_EQ(p.view(context(in)),nullptr);
  }
}
TEST(ContactTerminalCandidate, CurrentBallOrAuthorityChangeRevokesEvenWithIdenticalMeans)
{
  for(int j=0;j<5;++j){auto in=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate p(in.request.expected_epoch);
    ASSERT_EQ(p.evaluate(in).status,ContactTerminalStatus::kBound);auto changed=in;
    if(j==0){changed.initial.execution.uav.position_m+=.001;}
    if(j==1){changed.initial.execution.previous_thrust_error_n+=.001;}
    if(j==2){changed.initial.execution.uav_motion.speed_mps+=.1;}
    if(j==3){changed.initial.execution.parameters.mass_kg+=.1;}
    if(j==4){changed.thrust_error_n+=.01;}
    EXPECT_EQ(p.view(context(changed)),nullptr)<<j;EXPECT_EQ(p.view(context(in)),nullptr)<<j;
  }
}
TEST(ContactTerminalCandidate, AdmissibleAdjacentWarmControlAndFailureClearedHistoryAreDistinct)
{
  auto first=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate cleared(first.request.expected_epoch),control(first.request.expected_epoch);
  ASSERT_EQ(cleared.evaluate(first).status,ContactTerminalStatus::kBound);
  const auto *w=cleared.view(context(first));ASSERT_TRUE(w);const auto command=w->solve.candidate->u[0];
  TerminalNominalState feedback;ASSERT_TRUE(TerminalNominalModel::rk4_step(first.request.x0,command,first.request.parameters,.05,&feedback));
  auto next=first;const auto config=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
  next.request=terminal_nmpc_replay::make_request(config,feedback,command,1);
  next.request.fixed_terminal_time_s=first.request.fixed_terminal_time_s;next.request.trajectory.source_time_s=first.packet.origin_time_s;
  next.points.erase(next.points.begin(),next.points.begin()+10);next.initial.point_index=10;
  next.initial.now_s=next.initial.execution_anchor_time_s=next.initial.interval_begin_s=next.initial.interval_end_s=next.request.request_time_s;
  next.initial.execution.state=feedback;next.initial.execution.previous_control=command;next.initial.execution.control=command;
  ASSERT_EQ(control.evaluate(first).status,ContactTerminalStatus::kBound);
  const auto warm=control.evaluate(next);ASSERT_EQ(warm.status,ContactTerminalStatus::kBound)<<warm.reason;
  ASSERT_TRUE(control.diagnostics());EXPECT_TRUE(control.diagnostics()->warm_start_accepted);
  auto changed=context(first);changed.initial.execution.uav.position_m+=.001;ASSERT_EQ(cleared.view(changed),nullptr);
  const auto cold=cleared.evaluate(next);ASSERT_EQ(cold.status,ContactTerminalStatus::kBound)<<cold.reason;
  ASSERT_TRUE(cleared.diagnostics());EXPECT_FALSE(cleared.diagnostics()->warm_start_accepted);
}
TEST(ContactTerminalCandidate, SameEpochResetCannotReuseGenerationOrSourceCache)
{
  auto in=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate p(in.request.expected_epoch);
  ASSERT_EQ(p.evaluate(in).status,ContactTerminalStatus::kBound);p.reset(in.request.expected_epoch);EXPECT_EQ(p.generation(),2U);no_payload(p,in);
  EXPECT_NE(p.evaluate(in).status,ContactTerminalStatus::kBound);in.initial.expected_generation=p.generation();
  const auto r=p.evaluate(in);EXPECT_EQ(r.status,ContactTerminalStatus::kBound)<<r.reason;EXPECT_FALSE(p.diagnostics()->warm_start_accepted);
}
TEST(ContactTerminalCandidate, NewRejectedRequestClearsHistoryAndCannotRevealPriorSuccess)
{
  auto in=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate p(in.request.expected_epoch);
  ASSERT_EQ(p.evaluate(in).status,ContactTerminalStatus::kBound);auto invalid=in;sequence(invalid,2);invalid.packet.channels[0].trusted_horizon_s=0;
  EXPECT_EQ(p.evaluate(invalid).status,ContactTerminalStatus::kPredictionRejected);no_payload(p,in);sequence(in,3);
  const auto r=p.evaluate(in);EXPECT_EQ(r.status,ContactTerminalStatus::kBound)<<r.reason;EXPECT_FALSE(p.diagnostics()->warm_start_accepted);
}
TEST(ContactTerminalCandidate, SequenceRegressionCannotLeaveCachedCandidate)
{
  auto in=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate p(in.request.expected_epoch);
  in.packet.sequence=in.initial.source_sequence=2;ASSERT_EQ(p.evaluate(in).status,ContactTerminalStatus::kBound);
  in.request.request_sequence=2;in.packet.sequence=in.initial.source_sequence=1;
  const auto r=p.evaluate(in);EXPECT_EQ(r.status,ContactTerminalStatus::kPredictionRejected);no_payload(p,in);
}
TEST(ContactTerminalCandidate, SameImmutablePredictionSupportsDistinctActualRequestsAndRevokesOldRequest)
{
  auto in=input(TerminalOfflineScenarioId::kStatic);in.request.request_sequence=101;ContactTerminalCandidate p(in.request.expected_epoch);
  auto r=p.evaluate(in);save("same_source_first",p,in,r);ASSERT_EQ(r.status,ContactTerminalStatus::kBound)<<r.reason;
  auto next=in;next.request.request_sequence=102;next.request.fixed_terminal_time_s=next.points[190].time_s;
  next.points.resize(191);next.terminal_interval_begin_s=*next.request.fixed_terminal_time_s;
  r=p.evaluate(next);save("same_source_next",p,next,r);
  ASSERT_EQ(r.status,ContactTerminalStatus::kBound)<<r.reason;ASSERT_NE(p.view(context(next)),nullptr);
  EXPECT_EQ(p.view(context(in)),nullptr);EXPECT_EQ(p.view(context(next)),nullptr);
}
TEST(ContactTerminalCandidate, ChangedSameSequencePayloadCannotReuseEvenIdenticalArtifactHash)
{
  for(int j=0;j<8;++j){auto in=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate p(in.request.expected_epoch);
    ASSERT_EQ(p.evaluate(in).status,ContactTerminalStatus::kBound);in.request.request_sequence=2;
    if(j==0){in.packet.points[1].error.position_ned_m+=.001;}
    if(j==1){in.packet.points[1].mean.position_ned_m.x()+=.001;}
    if(j==2){in.packet.channels[0].trusted_horizon_s=.9;}
    if(j==3){in.packet.deck_motion.speed_mps+=.1;}
    if(j==4){in.packet.maximum_observation_age_s+=.01;}
    if(j==5){in.packet.points[1].mean.trusted=true;}
    if(j==6){in.packet.artifact_sha256=std::string(64,'c');}
    if(j==7){in.packet.points[1].mean.angular_acceleration_ned_radps2.x()+=.001;}
    const auto r=p.evaluate(in);EXPECT_EQ(r.status,ContactTerminalStatus::kPredictionRejected)<<j<<r.reason;
    EXPECT_FALSE(p.diagnostics());no_payload(p,in);
  }
}
TEST(ContactTerminalCandidate, ClockFaultStaleAndTrustedHorizonRefuseBeforeSolve)
{
  for(int j=0;j<5;++j){auto in=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate p(in.request.expected_epoch);
    if(j==0){in.packet.observation_time_s-=1;}if(j==1){in.packet.publish_time_s+=1;}
    if(j==2){in.packet.channels[2].trusted_horizon_s=.5;}if(j==3){in.initial.relative_clock_error_s=.001;}
    if(j==4){in.packet.tail_or_ood=true;}
    EXPECT_NE(p.evaluate(in).status,ContactTerminalStatus::kBound);EXPECT_FALSE(p.diagnostics());no_payload(p,in);
  }
}
TEST(ContactTerminalCandidate, FullTerminalRequestCannotBindAnIncompleteGrid)
{
  auto in=input(TerminalOfflineScenarioId::kStatic);in.points.pop_back();ContactTerminalCandidate p(in.request.expected_epoch);
  EXPECT_EQ(p.evaluate(in).status,ContactTerminalStatus::kInvalidInput);EXPECT_FALSE(p.diagnostics());no_payload(p,in);
}
TEST(ContactTerminalCandidate, BadFineGridAfterActualSolveClearsCandidateAndHistory)
{
  auto in=input(TerminalOfflineScenarioId::kStatic);ContactTerminalCandidate p(in.request.expected_epoch);
  in.points.erase(in.points.begin()+1,in.points.begin()+9);const auto r=p.evaluate(in);
  EXPECT_EQ(r.status,ContactTerminalStatus::kCoverageRejected)<<r.reason;ASSERT_TRUE(p.diagnostics());EXPECT_TRUE(p.diagnostics()->solver_called);
  no_payload(p,in);in=input(TerminalOfflineScenarioId::kStatic);sequence(in,2);
  EXPECT_EQ(p.evaluate(in).status,ContactTerminalStatus::kBound);EXPECT_FALSE(p.diagnostics()->warm_start_accepted);
}
TEST(ContactTerminalCandidate, ShortCaptureExclusionReturnsNoCandidateBackendOrPlantAdvance)
{
  auto in=input(TerminalOfflineScenarioId::kStatic,1,1);ContactTerminalCandidate p(in.request.expected_epoch);
  const auto before=TerminalNominalModel::pack_state(in.request.x0);const auto r=p.evaluate(in);save("short_unreachable_capture",p,in,r);
  EXPECT_EQ(r.status,ContactTerminalStatus::kUnreachable)<<r.reason;EXPECT_FALSE(p.diagnostics());
  ASSERT_TRUE(r.vertical_reachability.applicable);EXPECT_GT(r.vertical_reachability.separation_lower_m,0.);no_payload(p,in);
  EXPECT_EQ(TerminalNominalModel::pack_state(in.request.x0),before);
}
TEST(ContactTerminalCandidate, ActualLargeBallCannotPromoteWhenNecessaryScreenPasses)
{
  auto a=input(TerminalOfflineScenarioId::kCombined);small(a);ContactTerminalCandidate p(a.request.expected_epoch);
  const auto small_r=p.evaluate(a);save("small_ball",p,a,small_r);ASSERT_EQ(small_r.status,ContactTerminalStatus::kBound)<<small_r.reason;
  auto b=a;sequence(b,2);small(b,100);const auto large_r=p.evaluate(b);save("large_ball",p,b,large_r);
  EXPECT_TRUE(large_r.reachability.not_excluded);EXPECT_EQ(large_r.status,ContactTerminalStatus::kCoverageRejected)<<large_r.reason;no_payload(p,b);
  EXPECT_GT(large_r.reachability.radius_upper_m,small_r.reachability.radius_upper_m);
}
TEST(ContactTerminalCandidate, FirstCommandUsesActualPreviousAndSatisfiesFrozenSlew)
{
  auto in=input(TerminalOfflineScenarioId::kTranslation);ContactTerminalCandidate p(in.request.expected_epoch);
  const auto r=p.evaluate(in);ASSERT_EQ(r.status,ContactTerminalStatus::kBound)<<r.reason;const auto *w=p.view(context(in));ASSERT_TRUE(w);
  EXPECT_EQ(TerminalNominalModel::pack_control(w->rollout.plan->entry_control),TerminalNominalModel::pack_control(in.request.previous_control));
  const auto delta=TerminalNominalModel::pack_control(w->solve.candidate->u[0])-TerminalNominalModel::pack_control(in.request.previous_control);
  EXPECT_LT(std::abs(delta(0)),3);EXPECT_LT(delta.tail<3>().cwiseAbs().maxCoeff(),.15);
}
TEST(ContactTerminalCandidate, FrozenAuthorityAndCaptureConstantsAreModelLimits)
{
  const auto in=input(TerminalOfflineScenarioId::kStatic);auto u=in.request.previous_control;Eigen::Matrix<double,39,1> path;
  u.collective_thrust_n=30;ASSERT_TRUE(TerminalNominalModel::path_margins(in.request.x0,u,u,in.request.trajectory.nodes[0],in.request.parameters,&path));EXPECT_DOUBLE_EQ(path(21),0);
  u.collective_thrust_n=30.01;ASSERT_TRUE(TerminalNominalModel::path_margins(in.request.x0,u,u,in.request.trajectory.nodes[0],in.request.parameters,&path));EXPECT_LT(path(21),0);
  auto x=in.request.x0;x.position_com_ned_m={.02,-.01,-(in.request.parameters.support_points_body_m[0].z()-in.request.parameters.r_bg_body_m.z())-.01};Eigen::Matrix<double,42,1> term;
  ASSERT_TRUE(TerminalNominalModel::terminal_margins(x,in.request.previous_control,in.request.trajectory.nodes[0],in.request.parameters,&term));
  EXPECT_NEAR(term.segment<4>(20).maxCoeff(),0,1e-12);x.position_com_ned_m.z()-=.001;
  ASSERT_TRUE(TerminalNominalModel::terminal_margins(x,in.request.previous_control,in.request.trajectory.nodes[0],in.request.parameters,&term));EXPECT_LT(term.segment<4>(20).minCoeff(),0);
}
TEST(ContactReachability, InvalidOverflowAndRoundingHaveNoNumericPayload)
{
  const auto in=input(TerminalOfflineScenarioId::kStatic);auto a=in.initial.execution,b=a;b.deck=in.request.trajectory.nodes.back();b.deck_motion={40,20,3,4};
  for(int j=0;j<6;++j){auto bad=a;double dt=1;if(j==0){dt=0;}if(j==1){bad.uav.position_m=-1;}if(j==2){bad.parameters.mass_kg=0;}
    if(j==3){bad.state.velocity_com_ned_mps.x()=NAN;}if(j==4){dt=INFINITY;}if(j==5){bad.uav.velocity_mps=std::numeric_limits<double>::max();dt=2;}
    const auto r=ContactTerminalCandidate::screen(bad,b,dt);EXPECT_FALSE(r.valid);EXPECT_TRUE(std::isnan(r.radius_upper_m));}
  const int old=std::fegetround();ASSERT_EQ(std::fesetround(FE_UPWARD),0);const auto r=ContactTerminalCandidate::screen(a,b,1);
  ASSERT_EQ(std::fesetround(old),0);EXPECT_FALSE(r.valid);
}
TEST(ContactReachability, IndependentCasesAndEveryRadiusChannelMonotonic)
{
  exclusive("reach_cases.jsonl");std::ofstream o("reach_cases.jsonl");o<<std::setprecision(17);
  std::mt19937_64 gen(2026101105);std::uniform_real_distribution<double> dist(-1,1);
  for(int k=0;k<400;++k){auto in=input(TerminalOfflineScenarioId::kStatic);auto a=in.initial.execution,b=a;
    a.parameters.mass_kg=.5+2*(1+dist(gen));b.parameters=a.parameters;double tau=.001+.4995*(1+dist(gen));
    for(int j=0;j<3;++j){a.state.position_com_ned_m(j)=dist(gen)*2;a.state.velocity_com_ned_mps(j)=dist(gen)*4;b.deck.position_ned_m(j)=dist(gen)*(k%2?30:1);}
    a.uav.position_m=.1*(1+dist(gen));a.uav.velocity_mps=.1*(1+dist(gen));b.deck_error.position_m=.1*(1+dist(gen));
    b.time_error_s=.01*(1+dist(gen));b.deck_motion.speed_mps=40;
    const auto r=ContactTerminalCandidate::screen(a,b,tau);ASSERT_TRUE(r.valid);
    for(int j=0;j<4;++j){auto aa=a,bb=b;if(j==0){aa.uav.position_m+=.01;}if(j==1){aa.uav.velocity_mps+=.01;}
      if(j==2){bb.deck_error.position_m+=.01;}if(j==3){bb.time_error_s+=.01;}
      const auto wide=ContactTerminalCandidate::screen(aa,bb,tau);ASSERT_TRUE(wide.valid);EXPECT_GE(wide.radius_upper_m,r.radius_upper_m);
      EXPECT_LE(wide.separation_lower_m,r.separation_lower_m);if(r.not_excluded){EXPECT_TRUE(wide.not_excluded);}
    }
    o<<"{\"p\":";array(o,a.state.position_com_ned_m);o<<",\"v\":";array(o,a.state.velocity_com_ned_mps);o<<",\"d\":";array(o,b.deck.position_ned_m);
    o<<",\"r\":["<<a.uav.position_m<<','<<a.uav.velocity_mps<<','<<b.deck_error.position_m<<','<<b.time_error_s<<"]";
    o<<",\"mass\":"<<a.parameters.mass_kg<<",\"tau\":"<<tau<<",\"radius\":"<<r.radius_upper_m<<",\"distance\":"<<r.distance_lower_m<<
      ",\"separation\":"<<r.separation_lower_m<<",\"not_excluded\":"<<(r.not_excluded?"true":"false")<<",\"physical\":";
    array(o,TerminalNominalModel::pack_parameters(a.parameters));o<<"}\n";
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp

namespace aruco_precision_landing_cpp
{
namespace
{
TEST(ContactTerminalCandidate, ObservedGridMetadataDoesNotAuthorizeKnownSyntheticOrHistoryFlags)
{
  for (int mutation = 0; mutation < 3; ++mutation) {
    auto in = input(TerminalOfflineScenarioId::kStatic); ContactTerminalCandidate planner(in.request.expected_epoch);
    in.request.observed_clock_grid = ContactObservedClockGrid{1000., 0, 2};
    in.request.initial_node_index = 2;
    if (mutation == 1) {in.use_delayed_validated_history = true;}
    if (mutation == 2) {in.use_cold_gap_reservation = true;}
    const auto r = planner.evaluate(in); EXPECT_EQ(r.status, ContactTerminalStatus::kInvalidInput);
    EXPECT_FALSE(planner.diagnostics()); no_payload(planner, in);
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
