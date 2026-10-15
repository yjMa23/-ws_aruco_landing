// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "slew_recovery_control.hpp"
#include "frozen_recovery.hpp"
#include "native_position_rate_adapter.hpp"
#include "terminal_continuous_plant.hpp"
#include "aruco_precision_landing_cpp/coordinate_transform.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <fstream>
#include <iomanip>

namespace aruco_precision_landing_cpp
{
namespace
{
std::ofstream fresh(const std::string & name)
{
  std::ifstream old(name);if(old.good()){throw std::runtime_error("refusing existing evidence: "+name);}
  std::ofstream out(name);out<<std::setprecision(17);return out;
}
template<class V> void emit(std::ostream & f,const V & v)
{f<<'[';for(int j=0;j<static_cast<int>(v.size());++j){if(j){f<<',';}f<<v[j];}f<<']';}
template<class V> void values(std::ostream & f,const V & v)
{for(const auto & a:v){f<<','<<a;}}
TerminalNominalControl control(const std::array<double,4> & u)
{return {u[0],{u[1],u[2],u[3]}};}
TerminalSyntheticDeckParameters motion(int scene)
{
  constexpr double pi=3.141592653589793238462643383279502884;
  TerminalSyntheticDeckParameters d;d.motion=static_cast<TerminalSyntheticDeckMotion>(scene);
  if(scene==1){d.translation_velocity_ned_mps={.15,-.05,0.};}
  if(scene==2){d.heave_amplitude_m=.015;d.heave_angular_frequency_radps=.6;d.heave_phase_rad=.2;}
  if(scene==3){d.roll_amplitude_rad=2*pi/180.;d.roll_angular_frequency_radps=.5;d.roll_phase_rad=.1;
    d.pitch_amplitude_rad=1.5*pi/180.;d.pitch_angular_frequency_radps=.4;d.pitch_phase_rad=-.2;}
  if(scene==4){d.translation_velocity_ned_mps={.1,-.03,0.};d.heave_amplitude_m=.01;d.heave_angular_frequency_radps=.5;d.heave_phase_rad=.15;
    d.roll_amplitude_rad=1.5*pi/180.;d.roll_angular_frequency_radps=.45;d.roll_phase_rad=.1;
    d.pitch_amplitude_rad=pi/180.;d.pitch_angular_frequency_radps=.35;d.pitch_phase_rad=-.15;}
  return d;
}
void metrics(std::ostream & f,const TerminalContinuousEvaluation & e)
{
  f<<"{\"path\":";emit(f,e.path_margins);f<<",\"terminal\":";emit(f,e.terminal_margins);f<<",\"gap\":";emit(f,e.gap_m);
  f<<",\"normal\":";emit(f,e.normal_speed_mps);f<<",\"tangent\":";emit(f,e.tangential_speed_mps);
  f<<",\"ep\":";emit(f,e.position_error_deck_m);f<<",\"ev\":";emit(f,e.velocity_error_deck_mps);f<<",\"eR\":";emit(f,e.attitude_error_rad);
  f<<",\"ew\":";emit(f,e.angular_rate_error_deck_radps);f<<",\"smooth\":";emit(f,std::array<double,3>{e.smooth_impulse_ns,e.smooth_energy_j,e.smooth_separating_speed_mps});f<<'}';
}
TEST(SlewRecovery, OriginalBoundsAndShortHoldProjection)
{
  const TerminalNominalControl a{20.,{1.49,-1.49,.1}}, r{15.,{5.,-5.,-3.}};
  auto u=slew_recovery_control(a,r,.03,true);ASSERT_TRUE(u);
  Eigen::Vector4d expected(18.2,1.5,-1.5,.01);
  EXPECT_LE((TerminalNominalModel::pack_control(*u)-expected).cwiseAbs().maxCoeff(),1e-14);
  auto unchanged=slew_recovery_control(a,a,.05,true);ASSERT_TRUE(unchanged);
  EXPECT_EQ(TerminalNominalModel::pack_control(*unchanged),TerminalNominalModel::pack_control(a));
  for(double dt:{.001,.02,.03,.05}){
    const auto next=slew_recovery_control(a,r,dt,true);ASSERT_TRUE(next);
    const Eigen::Vector4d delta=Eigen::Vector4d(3.,.15,.15,.15)*(dt/.05);
    EXPECT_TRUE(((TerminalNominalModel::pack_control(*next)-TerminalNominalModel::pack_control(a)).cwiseAbs().array()<=delta.array()+1e-14).all());
  }
}
TEST(SlewRecovery, InvalidBoundaryProducesNoControl)
{
  const TerminalNominalControl a{20.,{0.,0.,0.}};
  EXPECT_FALSE(slew_recovery_control(a,a,.05,false));
  for(double dt:{0.,-.01,.051,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}){
    EXPECT_FALSE(slew_recovery_control(a,a,dt,true));
  }
  auto bad=a;bad.collective_thrust_n=31.;EXPECT_FALSE(slew_recovery_control(bad,a,.05,true));
  bad=a;bad.body_rate_sp_frd_radps.x()=-1.5001;EXPECT_FALSE(slew_recovery_control(bad,a,.05,true));
  bad=a;bad.collective_thrust_n=-1.;EXPECT_FALSE(slew_recovery_control(a,bad,.05,true));
  bad=a;bad.body_rate_sp_frd_radps.y()=std::numeric_limits<double>::quiet_NaN();EXPECT_FALSE(slew_recovery_control(a,bad,.05,true));
}
void continuous(const frozen_recovery::Case & c)
{
  SCOPED_TRACE(c.name);const auto p=TerminalNominalModel::synthetic_development_parameters();const auto deck=motion(c.scene);
  TerminalNominalState x;x.position_com_ned_m={c.initial[0],c.initial[1],c.initial[2]};x.velocity_com_ned_mps={c.initial[3],c.initial[4],c.initial[5]};
  x.orientation_body_frd_to_ned={c.initial[6],c.initial[7],c.initial[8],c.initial[9]};auto previous=control(c.previous);
  NativePositionRateAdapter native(29.43);auto steps=fresh(c.name+"_steps.jsonl"), csv=fresh(c.name+"_native.csv");
  csv<<"group,step,time,reset,dt,scale,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,spx,spy,spz,svx,svy,svz,sax,say,saz,yaw,yawspeed,ovx,ovy,ovz,oax,oay,oaz,tx,ty,tz,dqw,dqx,dqy,dqz,wx,wy,wz,T,body_tz,gT,gwx,gwy,gwz\n";
  double time=c.start_time;bool recovered=false;int n=0;double path_min=1e100,interval_min=1e100;std::vector<double> wall;
  for(const auto & target:c.targets){
    ASSERT_NEAR(time,target[0],1e-10);const auto started=std::chrono::steady_clock::now();
    RigidPointKinematics g{x.position_com_ned_m,x.velocity_com_ned_mps,p.gravity_mps2*Eigen::Vector3d::UnitZ()-previous.collective_thrust_n/p.mass_kg*(x.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ())};
    const auto b=shift_rigid_body_point(g,x.orientation_body_frd_to_ned,previous.body_rate_sp_frd_radps,Eigen::Vector3d::Zero(),-p.r_bg_body_m);ASSERT_TRUE(b);
    NativeExecutionState s{b->position_ned_m,b->velocity_ned_mps,b->acceleration_ned_mps2,x.orientation_body_frd_to_ned};
    auto sp=PositionControl::empty_trajectory_setpoint;
    for(int j=0;j<3;++j){sp.position[j]=target[2+j];sp.velocity[j]=target[5+j];sp.acceleration[j]=target[8+j];}sp.yaw=target[11];sp.yawspeed=target[12];
    const auto requested=native.update(s,sp,target[1]);ASSERT_TRUE(requested);
    const TerminalNominalControl raw{requested->collective_thrust_n,requested->body_rate_frd_radps};
    if(n==0){EXPECT_LE((TerminalNominalModel::pack_control(raw)-TerminalNominalModel::pack_control(control(c.raw_first))).cwiseAbs().maxCoeff(),1e-12);}
    const auto u=slew_recovery_control(previous,raw,target[1],true);ASSERT_TRUE(u);
    csv<<c.name<<','<<n<<','<<time<<','<<(n==0)<<','<<target[1]<<",29.43";
    values(csv,s.position_ned_m);values(csv,s.velocity_ned_mps);values(csv,s.acceleration_ned_mps2);const auto & q=s.orientation_body_to_ned;
    csv<<','<<q.w()<<','<<q.x()<<','<<q.y()<<','<<q.z();values(csv,sp.position);values(csv,sp.velocity);values(csv,sp.acceleration);csv<<','<<sp.yaw<<','<<sp.yawspeed;
    csv<<','<<requested->local.vx<<','<<requested->local.vy<<','<<requested->local.vz;values(csv,requested->local.acceleration);values(csv,requested->local.thrust);values(csv,requested->attitude.q_d);
    values(csv,requested->body_rate_frd_radps);csv<<','<<requested->collective_thrust_n<<','<<requested->attitude.thrust_body[2];values(csv,TerminalNominalModel::pack_control(*u));csv<<'\n';
    wall.push_back(std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count());++n;
    const double end=target[0]+target[1];
    while(time<end){
      const double next_time=std::min(end,time+.005),dt=next_time-time;TerminalNominalState next,exact;TerminalContinuousEvaluation e,left;std::array<double,20> interval;
      ASSERT_TRUE(TerminalContinuousPlant::step(x,*u,p,dt,&next));ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x,*u,p,dt,&exact));
      EXPECT_LE((TerminalNominalModel::pack_state(next)-TerminalNominalModel::pack_state(exact)).cwiseAbs().maxCoeff(),1e-10);
      ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,*u,previous,p,deck,time-1000.,&left));
      EXPECT_GE(*std::min_element(left.path_margins.begin(),left.path_margins.end()),-1e-8);
      ASSERT_TRUE(TerminalContinuousPlant::interval_lower_bounds(x,next,*u,p,deck,time-1000.,dt,&interval));
      interval_min=std::min(interval_min,*std::min_element(interval.begin(),interval.end()));ASSERT_GT(interval_min,0.);
      ASSERT_TRUE(TerminalContinuousPlant::evaluate(next,*u,previous,p,deck,next_time-1000.,&e));
      path_min=std::min(path_min,*std::min_element(e.path_margins.begin(),e.path_margins.end()));EXPECT_GE(path_min,-1e-8);ASSERT_GT(*std::min_element(e.gap_m.begin(),e.gap_m.end()),0.);
      steps<<"{\"a\":"<<time<<",\"b\":"<<next_time<<",\"x\":";emit(steps,TerminalNominalModel::pack_state(x));steps<<",\"next\":";emit(steps,TerminalNominalModel::pack_state(next));
      steps<<",\"u\":";emit(steps,TerminalNominalModel::pack_control(*u));steps<<",\"old\":";emit(steps,TerminalNominalModel::pack_control(previous));steps<<",\"metrics\":";metrics(steps,e);steps<<",\"interval\":";emit(steps,interval);steps<<"}\n";
      x=next;time=next_time;
    }
    previous=*u;
    if(c.fault_z-x.position_com_ned_m.z()>=.05&&x.velocity_com_ned_mps.z()<0.){recovered=true;break;}
  }
  EXPECT_TRUE(recovered);EXPECT_LE(time-c.fault_time,.8);auto out=fresh(c.name+"_summary.json");
  out<<"{\"final\":";emit(out,TerminalNominalModel::pack_state(x));out<<",\"end_time\":"<<time<<",\"path_min\":"<<path_min<<",\"interval_min\":"<<interval_min<<",\"recovered\":"<<(recovered?"true":"false")<<",\"controller_wall_s\":";emit(out,wall);out<<",\"actual_touchdown\":false}\n";
}
TEST(SlewRecovery, AllOriginalLegalRecoveryStartsContinuouslyReachOriginalCheckpoint)
{
  auto physical=fresh("physical.json");emit(physical,TerminalNominalModel::pack_parameters(TerminalNominalModel::synthetic_development_parameters()));physical<<'\n';physical.close();
  ASSERT_EQ(frozen_recovery::cases.size(),19u);for(const auto & c:frozen_recovery::cases){continuous(c);}
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
