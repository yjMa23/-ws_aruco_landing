// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <vector>
#include "contact_postcapture_evaluator.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
using E=ContactPostcaptureEvaluator;
using V13=Eigen::Matrix<double,13,1>;

PostcaptureState from_vector(const V13 & v,bool contacted)
{
  PostcaptureState s;
  s.physical.position_com_ned_m=v.head<3>();s.physical.velocity_com_ned_mps=v.segment<3>(3);
  s.physical.orientation_body_frd_to_ned=Eigen::Quaterniond(v(6),v(7),v(8),v(9));
  s.omega_body_radps=v.tail<3>();s.contacted=contacted;return s;
}
TerminalNominalControl control(const std::array<double,4> & v)
{return {v[0],Eigen::Vector3d(v[1],v[2],v[3])};}
struct Fixture
{
  std::string name,expected_failure;
  PostcaptureState initial{};TerminalNominalControl u{},old{};
  TerminalSyntheticDeckParameters motion{};PostcaptureCacheIdentity identity{};
  double start{0.},end{1.},window_lo{0.},window_hi{.25};
  bool expect_touch{false},expect_rebound{false},expect_settle{false};
};
#include "fixture_inputs.hpp"

std::ofstream fresh(const std::string & name)
{std::ofstream f(name,std::ios::trunc);f<<std::setprecision(17);return f;}
template<typename Array> void emit(std::ostream & o,const Array & a)
{o<<'[';for(int j=0;j<static_cast<int>(a.size());++j){if(j){o<<',';}o<<a[j];}o<<']';}
void emit4(std::ostream & o,const std::array<Eigen::Vector3d,4> & a)
{o<<'[';for(int j=0;j<4;++j){if(j){o<<',';}emit(o,a[j]);}o<<']';}
void emit_eval(std::ostream & o,const PostcaptureEvaluation & e)
{
  o<<"{\"rho\":";emit4(o,e.rho);o<<",\"vrel\":";emit4(o,e.relative_velocity);
  o<<",\"forces\":";emit4(o,e.force_ned);o<<",\"fn\":";emit(o,e.normal_force_n);
  o<<",\"derivative\":";emit(o,e.derivative);o<<",\"power\":";emit(o,e.integral_rate);
  o<<",\"path\":";emit(o,e.original.path_margins);o<<",\"terminal\":";emit(o,e.original.terminal_margins);
  o<<",\"eR\":";emit(o,e.original.attitude_error_rad);o<<",\"ew\":";emit(o,e.original.angular_rate_error_deck_radps);
  o<<",\"proxy\":";emit(o,std::array<double,3>{e.original.smooth_impulse_ns,e.original.smooth_energy_j,e.original.smooth_separating_speed_mps});
  o<<",\"energy\":"<<e.energy_j<<'}';
}
void emit_motion(std::ostream & o,const TerminalSyntheticDeckParameters & p)
{
  o<<"{\"mode\":"<<static_cast<int>(p.motion)<<",\"origin\":";emit(o,p.origin_ned_m);
  o<<",\"translation\":";emit(o,p.translation_velocity_ned_mps);
  o<<",\"heave\":";emit(o,std::array<double,3>{p.heave_amplitude_m,p.heave_angular_frequency_radps,p.heave_phase_rad});
  o<<",\"roll\":";emit(o,std::array<double,3>{p.roll_amplitude_rad,p.roll_angular_frequency_radps,p.roll_phase_rad});
  o<<",\"pitch\":";emit(o,std::array<double,3>{p.pitch_amplitude_rad,p.pitch_angular_frequency_radps,p.pitch_phase_rad});o<<'}';
}

struct Run
{
  V13 final{V13::Zero()},integral{V13::Zero()};
  double first{-1.},max_energy_error{0.},max_linear_error{0.},max_angular_error{0.},max_omega{0.};
  double settled_at{-1.},max_gap_after_contact{0.},max_exact_error{0.};
  int count{0},pre_count{0};bool rebound{false},settled{false};std::string failure;
};

/** @brief 真正积分一个冻结fixture，保存实际cache/状态/力/事件；不会发布或合成控制。 */
Run run(const Fixture & f,double h,int resolution)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();const PostcaptureParameters c;
  const std::string stem=f.name+"_h"+std::to_string(resolution);
  auto input=fresh(stem+"_input.json");input<<"{\"name\":\""<<f.name<<"\",\"h\":"<<h<<",\"start\":"<<f.start<<",\"end\":"<<f.end<<",\"initial\":";emit(input,E::pack(f.initial));
  input<<",\"u\":";emit(input,TerminalNominalModel::pack_control(f.u));input<<",\"old\":";emit(input,TerminalNominalModel::pack_control(f.old));
  input<<",\"physical\":";emit(input,TerminalNominalModel::pack_parameters(m));input<<",\"contact\":";emit(input,std::array<double,5>{c.stiffness_npm,c.damping_ns_pm,c.friction,c.tangent_epsilon_mps,c.rate_time_constant_s});
  input<<",\"window\":";emit(input,std::array<double,2>{f.window_lo,f.window_hi});input<<",\"motion\":";emit_motion(input,f.motion);
  input<<",\"identity\":{\"epoch\":"<<f.identity.epoch<<",\"source_epoch\":"<<f.identity.source_epoch<<",\"adoption\":"<<f.identity.adoption_sequence<<",\"source\":\""<<f.identity.source<<"\",\"created\":"<<f.identity.created_time_s<<",\"adopted\":"<<f.identity.adopted_time_s<<",\"input_time\":"<<f.identity.input_time_s<<"},\"landing_success\":null}\n";input.close();
  auto steps=fresh(stem+"_steps.jsonl");Run result;
  EXPECT_TRUE(E::valid_identity(f.identity));
  PostcaptureState x=f.initial;PostcaptureEvaluation initial;
  EXPECT_TRUE(E::evaluate(x,f.u,f.old,m,c,f.motion,f.start,&initial));
  const Eigen::Vector3d p0=m.mass_kg*x.physical.velocity_com_ned_mps;
  const Eigen::Vector3d l0=x.physical.orientation_body_frd_to_ned*(m.inertia_com_body_kgm2*x.omega_body_radps);
  double dwell=0.;PostcaptureDwellExclusion evidence(f.start);
  auto dwell_points=fresh(stem+"_dwell_points.csv");dwell_points << "time_s,quiet\n";
  const auto record_point=[&](double t,std::optional<bool> quiet){evidence.observe(t,quiet);dwell_points << t << "," << (quiet?int(*quiet):-1) << "\n";};
  record_point(f.start,E::sampled_quiet(x.contacted,initial,m));
  const int n=static_cast<int>(std::llround((f.end-f.start)/h));
  for(int k=0;k<n;++k){
    const double a=f.start+k*h,b=f.start+(k+1)*h;PostcaptureStep next;
    const bool ok=E::step(x,f.u,f.old,m,c,f.motion,a,b-a,&next);
    if(!ok){
      result.failure=next.failure;auto failed=fresh(stem+"_failed_trial.json");
      failed<<"{\"a\":"<<a<<",\"b\":"<<b<<",\"x\":";emit(failed,E::pack(x));
      failed<<",\"next_transaction\":";emit(failed,E::pack(next.next));
      failed<<",\"failure\":\""<<next.failure<<"\",\"event_time\":"<<next.event_time_s<<",\"event_x\":";emit(failed,E::pack(next.event_state));failed<<",\"event_foot\":"<<next.event_foot<<"}\n";
      EXPECT_EQ(next.failure,f.expected_failure);EXPECT_EQ((E::pack(x)-E::pack(next.next)).cwiseAbs().maxCoeff(),0.);break;
    }
    const auto contact_seconds=E::sampled_contact_duration_s(next,b-a);
    if(!contact_seconds){ADD_FAILURE()<<"invalid contact time split";result.failure="INVALID_CONTACT_TIME_SPLIT";break;}
    if(!x.contacted&&!next.first_contact){
      TerminalNominalState reference;
      if(!TerminalContinuousPlant::step(x.physical,f.u,m,b-a,&reference)){
        ADD_FAILURE()<<"original plant regression failed";result.failure="ORIGINAL_PLANT_FAILURE";break;
      }
      EXPECT_EQ((TerminalNominalModel::pack_state(reference)-TerminalNominalModel::pack_state(next.next.physical)).cwiseAbs().maxCoeff(),0.);
      ++result.pre_count;
    }
    result.max_exact_error=std::max(result.max_exact_error,next.exact_error);
    PostcaptureEvaluation e;EXPECT_TRUE(E::evaluate(next.next,f.u,f.old,m,c,f.motion,b,&e));
    result.integral+=next.integrals;
    if(next.first_contact){
      EXPECT_FALSE(x.contacted);EXPECT_LT(next.precontact_duration_s,b-a+1e-15);
      result.first=next.event_time_s;
      EXPECT_EQ((next.event_state.omega_body_radps-f.u.body_rate_sp_frd_radps).norm(),0.);
      EXPECT_LE(std::abs(e.original.path_margins[37]-.75),1e-12);
    }
    result.max_omega=std::max(result.max_omega,next.next.omega_body_radps.norm());
    result.max_energy_error=std::max(result.max_energy_error,std::abs(e.energy_j-initial.energy_j-result.integral(10)-result.integral(11)+result.integral(12)));
    result.max_linear_error=std::max(result.max_linear_error,(m.mass_kg*next.next.physical.velocity_com_ned_mps-p0-result.integral.segment<3>(4)).cwiseAbs().maxCoeff());
    const Eigen::Vector3d angular=next.next.physical.orientation_body_frd_to_ned*(m.inertia_com_body_kgm2*next.next.omega_body_radps);
    result.max_angular_error=std::max(result.max_angular_error,(angular-l0-result.integral.segment<3>(7)).cwiseAbs().maxCoeff());
    const auto quiet_sample=E::sampled_quiet(next.next.contacted,e,m);const bool quiet=quiet_sample.value_or(false);
    if(next.dwell_points.empty()){record_point(b,quiet_sample);}
    else{for(const auto & point:next.dwell_points){record_point(point.time_s,point.quiet);}}
    double min_gap=std::numeric_limits<double>::infinity(),max_normal=-min_gap;
    for(int j=0;j<4;++j){
      EXPECT_GE(e.normal_force_n(j),0.);EXPECT_LE(e.integral_rate(12),1e8);EXPECT_GE(e.integral_rate(12),-1e-10);
      const auto & rho=e.rho[j];const auto & v=e.relative_velocity[j];
      min_gap=std::min(min_gap,rho.z());max_normal=std::max(max_normal,v.z());
      if(next.next.contacted){result.max_gap_after_contact=std::max(result.max_gap_after_contact,rho.z());}
    }
    if(next.next.contacted&&e.normal_force_n.sum()==0.&&min_gap>1e-7&&max_normal>0.){result.rebound=true;}
    dwell=quiet?dwell+*contact_seconds:0.;
    if(!result.settled&&dwell>=.10-1e-12){result.settled=true;result.settled_at=b;}
    steps<<"{\"a\":"<<a<<",\"b\":"<<b<<",\"x\":";emit(steps,E::pack(x));steps<<",\"next\":";emit(steps,E::pack(next.next));
    steps<<",\"pre_contacted\":"<<x.contacted<<",\"next_contacted\":"<<next.next.contacted<<",\"first\":"<<next.first_contact<<",\"event_time\":"<<next.event_time_s<<",\"event_foot\":"<<next.event_foot<<",\"event_x\":";emit(steps,E::pack(next.event_state));
    steps<<",\"pre_dt\":"<<next.precontact_duration_s<<",\"exact_error\":"<<next.exact_error<<",\"post_dt\":";emit(steps,next.post_dt);
    steps<<",\"internal_rejected\":"<<next.internal_rejected<<",\"max_local_ratio\":"<<next.max_local_ratio;
    steps<<",\"delta\":";emit(steps,next.integrals);steps<<",\"cum\":";emit(steps,result.integral);steps<<",\"eval\":";emit_eval(steps,e);steps<<"}\n";
    x=next.next;++result.count;
  }
  result.final=E::pack(x);EXPECT_EQ(result.failure,f.expected_failure);
  EXPECT_EQ(result.first>=0.,f.expect_touch);
  if(f.expect_rebound){EXPECT_TRUE(result.rebound);}
  if(f.name=="REBOUND"){EXPECT_FALSE(result.rebound);}
  if(f.name=="WINDOW_OUTSIDE"){EXPECT_FALSE(result.first>=f.window_lo&&result.first<=f.window_hi);}
  if(f.expect_settle){EXPECT_TRUE(result.settled);}
  if(f.name=="SINGLE_FOOT"){EXPECT_GT(result.max_omega,1e-3);}
  EXPECT_LE(result.max_exact_error,1e-10);EXPECT_LE(result.max_energy_error,.001);
  EXPECT_LE(result.max_linear_error,2e-9);EXPECT_LE(result.max_angular_error,2e-5);
  auto summary=fresh(stem+"_summary.json");
  summary<<"{\"name\":\""<<f.name<<"\",\"h\":"<<h<<",\"actual_steps\":"<<result.count<<",\"pre_steps\":"<<result.pre_count<<",\"first_contact\":"<<result.first<<",\"inside_window\":"<<(result.first>=f.window_lo&&result.first<=f.window_hi)<<",\"rebound\":"<<result.rebound<<",\"settled\":"<<result.settled<<",\"settled_at\":"<<result.settled_at<<",\"max_separation_gap\":"<<result.max_gap_after_contact<<",\"max_omega\":"<<result.max_omega<<",\"max_energy_error\":"<<result.max_energy_error<<",\"max_linear_error\":"<<result.max_linear_error<<",\"max_angular_error\":"<<result.max_angular_error<<",\"max_exact_error\":"<<result.max_exact_error<<",\"failure\":\""<<result.failure<<"\",\"final\":";emit(summary,result.final);summary<<",\"integral\":";emit(summary,result.integral);
  const double evidence_end=f.start+result.count*h;const auto upper=evidence.upper_bound_s(evidence_end);
  summary<<",\"dwell_evidence_end_s\":"<<evidence_end<<",\"continuous_dwell_upper_s\":";if(upper){summary<<*upper;}else{summary<<"null";}
  summary<<",\"continuous_dwell_excluded\":"<<(upper&&*upper<.10)<<",\"continuous_dwell_qualified\":false";
  summary<<",\"landing_success\":null,\"real_contact\":false}\n";
  return result;
}

TEST(ContactPostcaptureMath, GoldenFourFeetForceMomentumAndDissipation)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();
  PostcaptureState s;s.physical.position_com_ned_m={0.,0.,-.196};s.physical.velocity_com_ned_mps={0.,0.,.02};s.contacted=true;
  PostcaptureEvaluation e;ASSERT_TRUE(E::evaluate(s,{}, {},m,{}, {},0.,&e));
  for(int j=0;j<4;++j){EXPECT_NEAR(e.normal_force_n(j),4.7,1e-11);}
  EXPECT_NEAR(e.derivative(5),(14.715-18.8)/1.5,1e-10);
  EXPECT_NEAR(e.derivative(10),-.188/.025,1e-9);EXPECT_NEAR(e.derivative(11),-.376/.030,1e-9);
  EXPECT_NEAR(e.integral_rate(12),.056,1e-10);
  auto f=fresh("golden.json");f<<"{\"x\":";emit(f,E::pack(s));f<<",\"eval\":";emit_eval(f,e);f<<"}\n";
}
TEST(ContactPostcaptureMath, NoAttractionAndRegularizedCoulomb)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();PostcaptureState s;
  s.physical.position_com_ned_m={0.,0.,-.196};s.physical.velocity_com_ned_mps={.1,0.,-.2};s.contacted=true;
  PostcaptureEvaluation e;ASSERT_TRUE(E::evaluate(s,{}, {},m,{}, {},0.,&e));EXPECT_EQ(e.normal_force_n.sum(),0.);
  s.physical.velocity_com_ned_mps.z()=.02;ASSERT_TRUE(E::evaluate(s,{}, {},m,{}, {},0.,&e));
  for(int j=0;j<4;++j){EXPECT_LE(e.force_ned[j].head<2>().norm(),.5*e.normal_force_n(j));EXPECT_LE(e.force_ned[j].head<2>().dot(s.physical.velocity_com_ned_mps.head<2>()),0.);}
}
TEST(ContactPostcaptureMath, InvalidInputsAreTransactional)
{
  const auto m=TerminalNominalModel::synthetic_development_parameters();PostcaptureState s;s.physical.position_com_ned_m.z()=-.21;
  PostcaptureStep output;auto bad=m;bad.inertia_com_body_kgm2.setZero();
  EXPECT_FALSE(E::step(s,{}, {},bad,{}, {},0.,.001,&output));EXPECT_EQ(output.failure,"INVALID_INPUT");
  EXPECT_EQ((E::pack(output.next)-E::pack(s)).norm(),0.);
  auto c=PostcaptureParameters{};c.stiffness_npm=-1;EXPECT_FALSE(E::step(s,{}, {},m,c,{},0.,.001,&output));
  s.physical.orientation_body_frd_to_ned=Eigen::Quaterniond(0,0,0,0);EXPECT_FALSE(E::step(s,{}, {},m,{}, {},0.,.001,&output));
  PostcaptureCacheIdentity identity{1,2,3,"SYN",1.,1.,1.};EXPECT_FALSE(E::valid_identity(identity));
  identity.source_epoch=1;identity.adopted_time_s=2.;EXPECT_FALSE(E::valid_identity(identity));
  identity.adopted_time_s=1.;EXPECT_TRUE(E::valid_identity(identity));
}
TEST(ContactPostcaptureExecution, ActualTrajectoriesAndConvergence)
{
  for(const auto & fixture:frozen_fixtures()){
    SCOPED_TRACE(fixture.name);const auto a=run(fixture,.001,1),b=run(fixture,.0005,2),c=run(fixture,.00025,4);
    if(!fixture.expected_failure.empty()){continue;}
    const auto d=(a.final-c.final).cwiseAbs();EXPECT_LE(d.head<3>().maxCoeff(),1e-5);
    EXPECT_LE(d.segment<3>(3).maxCoeff(),1e-3);EXPECT_LE(d.segment<4>(6).maxCoeff(),1e-4);EXPECT_LE(d.tail<3>().maxCoeff(),.01);
    EXPECT_LE(std::abs(a.integral.head<4>().sum()-c.integral.head<4>().sum()),.002);
    Eigen::Matrix<double,13,1> scales;scales<<1e-5,1e-5,1e-5,1e-3,1e-3,1e-3,1e-4,1e-4,1e-4,1e-4,.01,.01,.01;
    EXPECT_LE(((b.final-c.final).cwiseQuotient(scales)).norm(),((a.final-c.final).cwiseQuotient(scales)).norm()+1e-7);
  }
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
