// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "observed_approach_control.hpp"
#include "../contact_observed_common_offline/observed_common_adapter.hpp"
#include "aruco_precision_landing_cpp/contact_candidate_rollout.hpp"
#include "frozen_vertical_profiles.hpp"
#include "frozen_source_profiles.hpp"
#include "terminal_continuous_plant.hpp"
#include "aruco_precision_landing_cpp/terminal_nmpc_closed_loop.hpp"

using namespace aruco_precision_landing_cpp;
namespace
{
void require(bool value, const std::string & reason) {if (!value) {throw std::runtime_error(reason);}}
std::ofstream fresh(const std::string & path)
{
  require(!std::filesystem::exists(path), "refuse existing evidence");
  std::ofstream out(path); out.exceptions(std::ios::badbit | std::ios::failbit);
  out << std::setprecision(17); return out;
}
template<class V> void emit(std::ostream & out, const V & v)
{out << '['; for (int j = 0; j < static_cast<int>(v.size()); ++j) {if (j) {out << ',';} out << v[j];} out << ']';}
template<class V> void csv_values(std::ostream & out, const V & v)
{for (const auto & value:v) {out << ',' << value;}}
Eigen::Matrix<double,90,1> packed(const ContactUncertaintyInput & c)
{
  Eigen::Matrix<double,90,1> r;
  r << TerminalNominalModel::pack_state(c.state), TerminalNominalModel::pack_control(c.control),
    TerminalNominalModel::pack_control(c.previous_control), TerminalNominalModel::pack_deck_node(c.deck),
    TerminalNominalModel::pack_parameters(c.parameters), c.uav.position_m, c.uav.velocity_mps,
    c.uav.orientation_rad, c.uav.angular_velocity_radps, c.deck_error.position_m, c.deck_error.velocity_mps,
    c.deck_error.orientation_rad, c.deck_error.angular_velocity_radps, c.thrust_error_n,
    c.previous_thrust_error_n, c.previous_rate_error_radps, c.time_error_s, c.uav_motion.speed_mps,
    c.uav_motion.acceleration_mps2, c.uav_motion.angular_speed_radps, c.uav_motion.angular_acceleration_radps2,
    c.deck_motion.speed_mps, c.deck_motion.acceleration_mps2, c.deck_motion.angular_speed_radps,
    c.deck_motion.angular_acceleration_radps2;
  return r;
}
bool positive(const Eigen::Matrix<double,39,1> & v)
{return v.allFinite() && (v.array() > 1e-9 + 2e-12 * v.array().abs()).all();}
void coverage(std::ostream & out, const ContactCandidateRolloutResult & r)
{
  out << "{\"status\":" << int(r.coverage.status) << ",\"reason\":" << std::quoted(r.coverage.reason)
    << ",\"valid\":" << r.coverage.valid << ",\"path_feasible\":" << r.coverage.path_feasible
    << ",\"terminal_feasible\":" << r.coverage.terminal_feasible << ",\"payload\":";
  if (!r.plan) {out << "null}"; return;}
  out << '['; emit(out,r.coverage.path_lower); out << ','; emit(out,r.coverage.terminal_lower); out << ", [";
  for (std::size_t j=0; j<r.coverage.cells.size(); ++j) {
    if (j) {out << ',';}
    const auto & c=r.coverage.cells[j]; const auto & right=r.plan->cells[j].right.execution;
    Eigen::Matrix<double,61,1> row;
    row << c.path_lower,c.curvature_mps2,c.enclosing_duration_s,c.mean_closure_errors,
      TerminalNominalModel::pack_state(right.state),right.uav.position_m,right.uav.velocity_mps,
      right.uav.orientation_rad,right.uav.angular_velocity_radps; emit(out,row);
  }
  out << "]]}";
}
/** @brief 单一独立执行器消费原5m初态；GT deck仅供actual约束评价，失败区间不推进。 */
void mission(int scene, const observed_common::Source & source)
{
  const auto evaluation=TerminalNmpcClosedLoop::reference_scenario(static_cast<TerminalOfflineScenarioId>(scene));
  const auto & parameters=evaluation.model; const auto & frames=source.episode(scene);
  auto attempts=fresh("scene_"+std::to_string(scene)+"_attempts.jsonl");
  auto events=fresh("scene_"+std::to_string(scene)+"_events.jsonl");
  auto steps=fresh("scene_"+std::to_string(scene)+"_steps.jsonl");
  auto controls=fresh("scene_"+std::to_string(scene)+"_native.csv");
  controls << "group,step,time,reset,dt,scale,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,spx,spy,spz,svx,svy,svz,sax,say,saz,yaw,yawspeed,ovx,ovy,ovz,oax,oay,oaz,tx,ty,tz,dqw,dqx,dqy,dqz,wx,wy,wz,T,body_tz\n";
  auto metrics=fresh("scene_"+std::to_string(scene)+"_metrics.json");
  FrozenBaselineBridge horizontal(TrackingControlMode::kPredictedPositionVelocityFeedforward);
  MotionPredictor predictor(frozen_source_profiles::motion());
  RelativeDescentController descent(frozen_vertical_profiles::descent()); NativePositionRateAdapter native(29.43);
  TerminalNominalState x; x.position_com_ned_m={.04,-.025,-5.};
  x.orientation_body_frd_to_ned=Eigen::Quaterniond(Eigen::AngleAxisd(.005,Eigen::Vector3d::UnitX()) *
    Eigen::AngleAxisd(-.007,Eigen::Vector3d::UnitY()));
  const auto initial=x; TerminalNominalControl cache{14.715,Eigen::Vector3d::Zero()}, old=cache;
  Eigen::Vector2d target_xy=x.position_com_ned_m.head<2>();
  std::optional<ContactApproachPlan> certificate; std::uint64_t adopted=1;
  int certificate_tick=-1, adopted_count=0, cached_count=0, samples=0, bootstrap=0, periods=0;
  bool had_qualified=false; double height_reference=5., time=1000.; std::string stop="MISSION_BUDGET";
  for (int tick=0; tick<600; ++tick) {
    const auto start=std::chrono::steady_clock::now(); const auto & frame=frames.at(tick);
    const double now=frame.origin_time, end=frames.at(tick+1).origin_time;
    require(std::abs(time-now)<=1e-10,"actual time mismatch");
    bool newly_adopted=false, may_advance=false; std::string kind;
    if (frame.continuous_accepted) {
      auto forecast=observed_common::forecast(frame,source,x,cache,parameters,1).forecast;
      ContactPredictionGuard guard(frame.epoch,ContactPredictionClock::kSynthetic,
        ContactPredictionPurpose::kOfflineSimulationJoint,source.proof_sha());
      require(guard.ingest(forecast.packet,now)==ContactPredictionStatus::kAccepted,"qualified source rejected");
      auto feedback=observed_common::feedback(frame,x,cache,parameters,.5,2.);
      const double height=frame.coarse.front().p.z()-feedback.body.position_ned_m.z();
      auto trial_descent=descent; auto trial_native=native;
      const auto vertical=trial_descent.update({height,true,true,false,.05}); require(bool(vertical),"invalid height input");
      feedback.horizontal.tracking.current_target_xy=target_xy;
      const auto predicted=predictor.predict(*feedback.horizontal.tracking.estimated_state,0.);
      require(bool(predicted),"original horizontal predictor rejected");
      feedback.horizontal.tracking.predicted_position_xy=predicted->position_ned.head<2>();
      feedback.horizontal.vertical_target_z_ned_m=frame.coarse.front().p.z()-vertical->height_reference_m;
      if (frozen_vertical_profiles::vertical_enabled) {
        feedback.horizontal.vertical_velocity_ned_mps=std::clamp(
          frozen_vertical_profiles::vertical_gain*frame.coarse.front().v.z()+vertical->vertical_reference_velocity_ned_mps,
          -frozen_vertical_profiles::vertical_limit,frozen_vertical_profiles::vertical_limit);
      }
      const auto position=horizontal.update(feedback.horizontal); require(bool(position),"native target missing");
      const auto output=trial_native.update(feedback.body,position->setpoint,.05); require(bool(output),"native command missing");
      controls << scene << ',' << tick << ',' << now << ",0,.05,29.43";
      csv_values(controls,feedback.body.position_ned_m);csv_values(controls,feedback.body.velocity_ned_mps);
      csv_values(controls,feedback.body.acceleration_ned_mps2);const auto & q=feedback.body.orientation_body_to_ned;
      controls << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
      csv_values(controls,position->setpoint.position);csv_values(controls,position->setpoint.velocity);
      csv_values(controls,position->setpoint.acceleration);controls << ',' << position->setpoint.yaw << ',' << position->setpoint.yawspeed
        << ',' << output->local.vx << ',' << output->local.vy << ',' << output->local.vz;
      csv_values(controls,output->local.acceleration);csv_values(controls,output->local.thrust);
      csv_values(controls,output->attitude.q_d);csv_values(controls,output->body_rate_frd_radps);
      controls << ',' << output->collective_thrust_n << ',' << output->attitude.thrust_body[2] << '\n';
      const TerminalNominalControl requested{output->collective_thrust_n,output->body_rate_frd_radps};
      const auto control=observed_approach_control(cache,requested); require(bool(control),"control projection rejected");
      ContactCandidateRolloutRequest request; request.initial=forecast.initial;
      request.initial.execution.control=*control; request.initial.execution.thrust_error_n=.001;
      request.initial.execution.previous_thrust_error_n=.001; request.initial.execution.previous_rate_error_radps=.0001;
      const auto prepared=guard.prepare(request.initial); require(bool(prepared.contact_input),"initial prepare failed");
      for (std::size_t j=0; j<frame.dense.size(); ++j) {request.points.push_back({now+frame.dense[j].mean.tau,j});}
      request.holds.push_back({request.points.back().time_s,*control,.001,.0001});
      request.terminal_interval_begin_s=request.points.back().time_s;
      const auto full=ContactCandidateRollout::build(guard,request);
      std::size_t prefix=0;
      if (full.plan) {for (const auto & cell:full.coverage.cells) {if (!positive(cell.path_lower)) {break;} ++prefix;} prefix=10*(prefix/10);}
      auto selected=full;
      if (prefix && prefix<full.coverage.cells.size()) {
        auto shorter=request; shorter.points.resize(prefix+1); shorter.holds.back().end_s=shorter.points.back().time_s;
        shorter.terminal_interval_begin_s=shorter.points.back().time_s;
        selected=ContactCandidateRollout::build(guard,shorter);
      }
      attempts << "{\"scene\":" << scene << ",\"tick\":" << tick << ",\"now\":" << now
        << ",\"episode\":" << std::quoted(frame.episode) << ",\"sequence\":" << frame.sequence << ",\"input90\":";
      emit(attempts,packed(*prepared.contact_input)); attempts << ",\"native\":";emit(attempts,TerminalNominalModel::pack_control(requested));
      attempts << ",\"projected\":";emit(attempts,TerminalNominalModel::pack_control(*control));
      attempts << ",\"setpoint_p\":";emit(attempts,std::array<float,3>{position->setpoint.position[0],position->setpoint.position[1],position->setpoint.position[2]});
      attempts << ",\"height_reference\":" << vertical->height_reference_m << ",\"full\":";coverage(attempts,full);
      attempts << ",\"prefix_cells\":" << prefix << ",\"selected\":";coverage(attempts,selected);attempts << "}\n";
      if (prefix>=10 && selected.plan && selected.coverage.path_feasible) {
        const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        if (elapsed>.05) {stop="ADOPTION_DEADLINE";}
        else {
          old=cache; cache=*control; certificate=*selected.plan; certificate_tick=tick; ++adopted; ++adopted_count;
          descent=trial_descent; native=trial_native; target_xy=position->horizontal.position_target_xy;
          height_reference=vertical->height_reference_m; had_qualified=true; newly_adopted=true;may_advance=true;kind="QUALIFIED_APPROACH";
        }
      }
    }
    if (!may_advance && stop!="ADOPTION_DEADLINE") {
      if (certificate && now>=certificate->begin_s && end<=certificate->end_s) {
        const auto it=std::find_if(certificate->cells.begin(),certificate->cells.end(),[&](const auto & cell){return std::abs(cell.left.execution_anchor_time_s-now)<=1e-10;});
        if (it!=certificate->cells.end()) {
          const auto & nominal=it->left.execution;
          const auto dq=nominal.state.orientation_body_frd_to_ned.conjugate()*x.orientation_body_frd_to_ned;
          const double theta=2.*std::atan2(dq.vec().norm(),std::abs(dq.w()));
          may_advance=(x.position_com_ned_m-nominal.state.position_com_ned_m).norm()<=nominal.uav.position_m &&
            (x.velocity_com_ned_mps-nominal.state.velocity_com_ned_mps).norm()<=nominal.uav.velocity_mps && theta<=nominal.uav.orientation_rad &&
            TerminalNominalModel::pack_control(cache)==TerminalNominalModel::pack_control(nominal.control) &&
            TerminalNominalModel::pack_control(old)==TerminalNominalModel::pack_control(nominal.previous_control);
          if (may_advance) {kind="CERTIFIED_CACHE"; ++cached_count;}
        }
      }
      if (!may_advance && !had_qualified && end<=1002.) {may_advance=true;kind="UNQUALIFIED_BOOTSTRAP";++bootstrap;}
      if (!may_advance) {stop=had_qualified?"QUALIFIED_PREFIX_EXHAUSTED":"BOOTSTRAP_TIMEOUT";}
    }
    const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    if (elapsed>.05) {may_advance=false;stop="COMPLETE_API_DEADLINE";}
    events << "{\"tick\":" << tick << ",\"now\":" << now << ",\"end\":" << end << ",\"source_accepted\":" << frame.continuous_accepted
      << ",\"source_status\":" << std::quoted(frame.status) << ",\"adopted\":" << newly_adopted << ",\"adoption\":" << adopted
      << ",\"certificate_tick\":" << certificate_tick << ",\"expiry\":" << (certificate?certificate->end_s:0.)
      << ",\"advance\":" << may_advance << ",\"kind\":" << std::quoted(kind) << ",\"elapsed_s\":" << elapsed
      << ",\"stop\":" << std::quoted(may_advance?"":stop) << ",\"height_reference\":" << height_reference << ",\"x\":";
    emit(events,TerminalNominalModel::pack_state(x));events << ",\"u\":";emit(events,TerminalNominalModel::pack_control(cache));
    events << ",\"old\":";emit(events,TerminalNominalModel::pack_control(old));events << "}\n";++periods;
    if (!may_advance) {break;}
    while (time<end) {
      const double b=std::min(end,time+.005);TerminalNominalState next,exact;TerminalContinuousEvaluation actual;
      require(TerminalContinuousPlant::step(x,cache,parameters,b-time,&next),"actual plant failure");
      require(TerminalContinuousPlant::exact_zoh(x,cache,parameters,b-time,&exact),"actual exact failure");
      require((TerminalNominalModel::pack_state(next)-TerminalNominalModel::pack_state(exact)).cwiseAbs().maxCoeff()<=1e-10,"actual numerical gate");
      require(TerminalContinuousPlant::evaluate(next,cache,old,parameters,evaluation.deck,b-1000.,&actual),"actual metric failure");
      steps << "{\"tick\":" << tick << ",\"a\":" << time << ",\"b\":" << b << ",\"kind\":" << std::quoted(kind)
        << ",\"adoption\":" << adopted << ",\"x\":";emit(steps,TerminalNominalModel::pack_state(x));steps << ",\"next\":";
      emit(steps,TerminalNominalModel::pack_state(next));steps << ",\"u\":";emit(steps,TerminalNominalModel::pack_control(cache));
      steps << ",\"old\":";emit(steps,TerminalNominalModel::pack_control(old));steps << ",\"path\":";emit(steps,actual.path_margins);
      steps << ",\"terminal\":";emit(steps,actual.terminal_margins);steps << ",\"gap\":";emit(steps,actual.gap_m);steps << "}\n";
      x=next;time=b;++samples;
    }
  }
  metrics << "{\"scene\":" << scene << ",\"stop\":" << std::quoted(stop) << ",\"end_time\":" << time
    << ",\"actual_steps\":" << samples << ",\"periods\":" << periods << ",\"adopted_commands\":" << adopted_count
    << ",\"certified_cache_periods\":" << cached_count << ",\"unqualified_bootstrap_periods\":" << bootstrap
    << ",\"height_reference\":" << height_reference << ",\"initial\":";emit(metrics,TerminalNominalModel::pack_state(initial));
  metrics << ",\"final\":";emit(metrics,TerminalNominalModel::pack_state(x));metrics << ",\"physical33\":";
  emit(metrics,TerminalNominalModel::pack_parameters(parameters));metrics << ",\"terminal_commands\":0,\"landing_success\":null,\"real_H_s\":0}\n";
}
}  // namespace

TEST(ObservedApproach, ProjectionRetainsOriginalControlBallsAndRejectsInvalidInput)
{
  const TerminalNominalControl previous{14.715,Eigen::Vector3d::Zero()};
  for (const auto & requested:{TerminalNominalControl{100.,Eigen::Vector3d(9.,-9.,9.)},
    TerminalNominalControl{.01,Eigen::Vector3d(-9.,9.,-9.)},previous})
  {
    const auto output=observed_approach_control(previous,requested);ASSERT_TRUE(output);
    const auto u=TerminalNominalModel::pack_control(*output),old=TerminalNominalModel::pack_control(previous);
    EXPECT_TRUE((u.array()>=Eigen::Vector4d(.001,-1.4999,-1.4999,-1.4999).array()).all());
    EXPECT_TRUE((u.array()<=Eigen::Vector4d(29.999,1.4999,1.4999,1.4999).array()).all());
    EXPECT_TRUE(((u-old).array().abs()<Eigen::Vector4d(2.998,.1498,.1498,.1498).array()).all());
    EXPECT_EQ(TerminalNominalModel::pack_control(*observed_approach_control(previous,requested)),u);
  }
  auto bad=previous;bad.collective_thrust_n=31.;EXPECT_FALSE(observed_approach_control(bad,previous));
  bad=previous;bad.body_rate_sp_frd_radps.x()=NAN;EXPECT_FALSE(observed_approach_control(bad,previous));
  bad=previous;bad.collective_thrust_n=0.;EXPECT_FALSE(observed_approach_control(previous,bad));
}
TEST(ObservedApproach, ActualFiveDevelopmentSourcesUseFiniteCertifiedPrefixes)
{
  const char * path=std::getenv("CONTACT_OBSERVED_EXPORT");ASSERT_NE(path,nullptr);
  const observed_common::Source source(path,ContactPredictionGuard::kControllerDevelopmentDerivedProofSha256);
  for (int scene=0;scene<5;++scene) {mission(scene,source);}
}
