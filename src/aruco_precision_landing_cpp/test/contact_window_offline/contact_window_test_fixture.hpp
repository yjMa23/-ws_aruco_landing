// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#ifndef CONTACT_WINDOW_TEST_FIXTURE_HPP_
#define CONTACT_WINDOW_TEST_FIXTURE_HPP_
#include <chrono>
#include "aruco_precision_landing_cpp/contact_window_task.hpp"
#include "runtime_control_ownership_test_fixture.hpp"
#include "terminal_nmpc_snapshot.hpp"
#include "terminal_continuous_plant.hpp"
namespace aruco_precision_landing_cpp::window_test
{
inline std::uint64_t synthetic_epoch() {return TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic).epoch;}
inline ContactWindowPolicy policy(unsigned confirmations=2)
{return {confirmations,.5,.8,1002,30,"explicit_synthetic_ideal_thrust_scale_not_PX4_calibration"};}
inline ContactWindowInput input(TerminalOfflineScenarioId id, const TerminalNominalState & state,
  const TerminalNominalControl & previous, int cycle, std::uint64_t generation, double scale=1)
{
  const auto c=TerminalNmpcClosedLoop::reference_scenario(id); ContactWindowInput out; auto & in=out.forecast;
#ifdef CONTACT_RESERVATION_TEST_INPUT
  in.reserve_constraint_margins=true;  // 仅新proposed测试target显式启用；旧fixture默认不变。
#endif
  in.request=terminal_nmpc_replay::make_request(c,state,previous,cycle); auto &r=in.request;
  auto &p=in.packet; p.clock=ContactPredictionClock::kSynthetic; p.position_frame=ContactPredictionFrame::kLocalNed;
  p.epoch=r.expected_epoch; p.sequence=cycle+1; p.prediction_valid=true;
  p.origin_time_s=p.observation_time_s=p.publish_time_s=p.receive_time_s=r.trajectory.source_time_s;
  p.maximum_observation_age_s=p.maximum_transport_age_s=.25;
  p.artifact_id=r.trajectory.provenance; p.artifact_sha256=std::string(64,'c');
  p.deck_motion={id==TerminalOfflineScenarioId::kInfeasible?40.0:5.0,2,3,1};
  for(auto &ch:p.channels){ch={ContactPredictionScope::kKnownSyntheticDeterministic,1};}
  for(int k=0;k<=200;++k){int hold=k==200?19:k/10, slice=k==200?10:k%10;
    double left=r.trajectory.epoch_origin_s+r.trajectory.node_times_s[hold];
    double right=r.trajectory.epoch_origin_s+r.trajectory.node_times_s[hold+1];
    double t=slice==10?right:left+(right-left)*slice/10;
    auto d=TerminalSyntheticDeckTrajectory::generate(c.deck,t-r.trajectory.epoch_origin_s,r.expected_epoch,
      r.trajectory.epoch_origin_s,r.trajectory.provenance).nodes.front();
    if(k%10==0){d=r.trajectory.nodes[k/10];}
    ContactPredictionPoint point; auto &m=point.mean; m.relative_time_s=t-p.origin_time_s;
    m.position_ned_m=d.position_ned_m; m.velocity_ned_mps=d.velocity_ned_mps;
    m.orientation_deck_to_ned=d.orientation_deck_up_to_ned;
    m.angular_velocity_ned_radps=d.orientation_deck_up_to_ned.toRotationMatrix()*d.angular_velocity_deck_radps;
    point.error={.0001*scale,.0001*scale,.0001*scale,.0001*scale};point.required_channels=15;
    p.points.push_back(point);in.points.push_back({t,static_cast<std::size_t>(k)});
  }
  auto &a=in.initial;a.clock=p.clock;a.epoch=p.epoch;a.expected_generation=generation;a.source_sequence=p.sequence;
  a.now_s=a.execution_anchor_time_s=a.interval_begin_s=a.interval_end_s=r.request_time_s;
  a.execution.state=state;a.execution.previous_control=previous;a.execution.control=previous;
  a.execution.parameters=r.parameters;a.execution.uav_motion={5,20,3,4};
  a.execution.uav={.0001*scale,.0001*scale,.0001*scale,.0001*scale};
  in.thrust_error_n=.001*scale;in.rate_error_radps=.0001*scale;
  out.terminal_times_s={1001};return out;
}
inline TerminalNominalState advance(const TerminalNominalState &x,const TerminalNominalControl &u,
  const TerminalNominalParameters &p)
{
  auto current=x;for(int j=0;j<10;++j){TerminalNominalState next;std::string reason;
    if(!TerminalContinuousPlant::step(current,u,p,.005,&next,&reason)){throw std::runtime_error(reason);}current=next;}
  return current;
}
struct Harness
{
  RuntimeControlThresholds limits{ownership_test::synthetic_limits()};
  RuntimeControlOwnershipStateMachine owner{limits};
  ContactWindowTask task;
  std::uint64_t sequence{0};
  AttitudeSnapshot ref;
  double complete_wall_s{0.0};
  explicit Harness(unsigned count=2):task(synthetic_epoch(),policy(count))
  {
    auto c=at(999.99);if(!owner.start_approach(c)){throw std::runtime_error(owner.last_rejection_reason());}
    refresh(999.995,true);
    auto scene=TerminalNmpcClosedLoop::reference_scenario(TerminalOfflineScenarioId::kStatic);
    freeze(scene.initial_previous_control,999.996);
  }
  RuntimeClock at(double t){return {t,synthetic_epoch(),++sequence,false};}
  void refresh(double t,bool position)
  {
    auto c=at(t);owner.observe_vehicle_state({ownership_test::signal(c)},c);
    c=at(t);owner.observe_heartbeat(ownership_test::signal(c),c);
    c=at(t);owner.observe_recovery_source(ownership_test::signal(c),c);
    c=at(t);owner.observe_feedback(ownership_test::feedback(position,c),c);
    if(owner.state()!=RuntimeControlOwnershipState::ABORT){c=at(t);owner.set_terminal_ready(ownership_test::readiness(c),c);}
  }
  void freeze(const TerminalNominalControl &u,double t, const Eigen::Quaterniond &q=Eigen::Quaterniond::Identity())
  {
    ref=ownership_test::reference(t,synthetic_epoch());ref.quaternion_wxyz={q.w(),q.x(),q.y(),q.z()};auto cmd=ownership_test::command(t,0,ref.epoch);
    cmd.source_time_s=t;cmd.normalized_thrust=u.collective_thrust_n/30;
    for(int j=0;j<3;++j){cmd.body_rate_frd_rad_s[j]=u.body_rate_sp_frd_radps(j);}
    if(!owner.freeze_previous_command(cmd,ref,at(t))){throw std::runtime_error(owner.last_rejection_reason());}
  }
  void confirmed()
  {
    if(!owner.request_handover(at(999.998))){throw std::runtime_error(owner.last_rejection_reason());}
    owner.record_request_result({owner.request_generation(),ControlModeRequestResult::ACCEPTED},at(999.999));
    refresh(1000,false);
  }
  ContactWindowEvaluation tick(ContactWindowInput &in)
  {
    ref.sample_time_s=in.forecast.initial.now_s;in.reference=ref;
    const auto clock=at(in.forecast.initial.now_s);const auto started=std::chrono::steady_clock::now();
    auto out=task.evaluate(in,owner,clock);
    complete_wall_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
    return out;
  }
};
}  // namespace aruco_precision_landing_cpp::window_test
#endif
