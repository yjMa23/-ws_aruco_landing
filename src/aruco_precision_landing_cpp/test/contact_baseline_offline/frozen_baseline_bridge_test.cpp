// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "frozen_baseline_bridge.hpp"
#include "frozen_source_profiles.hpp"
#include "aruco_precision_landing_cpp/coordinate_transform.hpp"
#include "terminal_continuous_plant.hpp"
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <stdexcept>

namespace aruco_precision_landing_cpp
{
namespace
{
constexpr double kDt = .05, kScale = 29.43;
const std::array<TrackingControlMode, 3> kModes{{
  TrackingControlMode::kPredictedPositionVelocityFeedforward,
  TrackingControlMode::kRelativeMpc, TrackingControlMode::kPredictionInformedReferenceMpc}};

std::ofstream fresh(const std::string & name)
{
  if (std::filesystem::exists(name)) {throw std::runtime_error("refuse existing evidence " + name);}
  std::ofstream f(name); f << std::setprecision(17); return f;
}

FrozenBaselineInput fixture(int k = 0)
{
  FrozenBaselineInput in;
  TargetStateEstimate e; e.position_ned = {.02 + .003*k, -.01, 0.};
  e.velocity_ned = {.06, -.02, 0.}; e.sample_time_s = 1000.+k*kDt;
  in.tracking.estimated_state = e; in.tracking.uav_position_xy = {.005, -.003};
  in.tracking.uav_velocity_xy = Eigen::Vector2d{.02, -.01};
  in.tracking.predicted_position_xy = (e.position_ned + .1*e.velocity_ned).head<2>();
  in.tracking.dt_s = kDt; in.tracking.visual_fresh = true;
  in.vertical_target_z_ned_m = -.6; in.vertical_velocity_ned_mps = 0.;
  DeckMotionPrediction p;
  for (int j = 0; j <= 20; ++j) {
    DeckMotionPredictionPoint point; point.relative_time_s = j*kDt;
    point.position_ned_m = e.position_ned + j*kDt*e.velocity_ned;
    point.position_ned_m.head<2>() -= in.tracking.uav_position_xy;
    p.points.push_back(point);
  }
  in.prediction = p;
  return in;
}

void equal_sp(const trajectory_setpoint_s & a, const trajectory_setpoint_s & b)
{
  for (int i = 0; i < 3; ++i) {
    for (const auto pair : {std::pair<float,float>{a.position[i],b.position[i]},
      {a.velocity[i],b.velocity[i]}, {a.acceleration[i],b.acceleration[i]}})
    {
      if (std::isnan(pair.first)) {EXPECT_TRUE(std::isnan(pair.second));}
      else {EXPECT_FLOAT_EQ(pair.first, pair.second);}
    }
  }
  EXPECT_FLOAT_EQ(a.yaw,b.yaw); EXPECT_TRUE(std::isnan(a.yawspeed) && std::isnan(b.yawspeed));
}

TEST(FrozenBaselineBridge, SourceProfilesAndUnknownMode)
{
  for (const auto mode : kModes) {
    const auto p = frozen_source_profiles::tracking(mode);
    EXPECT_TRUE(p.adaptive_relative_velocity_gain_enabled);
    EXPECT_DOUBLE_EQ(p.adaptive_relative_velocity_gain_parameters.max_gain,1.2);
    EXPECT_DOUBLE_EQ(p.velocity_feedforward_gain,
      mode==TrackingControlMode::kPredictionInformedReferenceMpc ? .25 : 1.);
  }
  const auto p = frozen_source_profiles::mpc();
  EXPECT_EQ(p.horizon_steps,20); EXPECT_DOUBLE_EQ(p.sample_period_s,.05);
  EXPECT_DOUBLE_EQ(p.maximum_acceleration_mps2,1.5);
  EXPECT_DOUBLE_EQ(p.maximum_acceleration_increment_mps2,.25);
  EXPECT_FALSE(p.relative_speed_envelope_enabled);
  EXPECT_THROW(FrozenBaselineBridge(TrackingControlMode::kRawVisualPosition), std::invalid_argument);
}

TEST(FrozenBaselineBridge, SixtyCyclesMatchIndependentOriginalClassWiringPerProfile)
{
  for (const auto mode : kModes) {
    FrozenBaselineBridge bridge(mode);
    auto parameters = frozen_source_profiles::tracking(mode);
    MovingTargetTrackingController primary(parameters);
    parameters.mode = TrackingControlMode::kPredictedPositionVelocityFeedforward;
    MovingTargetTrackingController parallel(parameters);
    PredictionInformedReference reference(frozen_source_profiles::reference());
    RelativeMpcController mpc(frozen_source_profiles::mpc()); ASSERT_TRUE(mpc.initialize());
    Eigen::Vector2d previous = Eigen::Vector2d::Zero(), target = previous;
    for (int k = 0; k < 60; ++k) {
      auto in = fixture(k); in.tracking.current_target_xy = target;
      in.terminal_phase = k>=20 && k<40;
      auto tracked_input = in.tracking;
      if (mode==TrackingControlMode::kPredictionInformedReferenceMpc) {
        const auto r = reference.evaluate({tracked_input.uav_position_xy,in.prediction});
        ASSERT_TRUE(r.valid); tracked_input.prediction_informed_position_xy=r.reference_xy_ned;
      }
      const auto command = primary.compute(tracked_input); ASSERT_TRUE(command);
      const auto rule = parallel.compute(tracked_input); ASSERT_TRUE(rule);
      MovingTargetTrackingCommand selected = *command;
      RelativeMpcResult result; Eigen::Vector2d acceleration = Eigen::Vector2d::Zero();
      bool has_acceleration = false;
      if (mode != TrackingControlMode::kPredictedPositionVelocityFeedforward) {
        RelativeMpcInput x;
        x.relative_state.head<2>()=in.tracking.estimated_state->position_ned.head<2>()-in.tracking.uav_position_xy;
        x.relative_state.tail<2>()=in.tracking.estimated_state->velocity_ned.head<2>()-*in.tracking.uav_velocity_xy;
        x.deck_velocity_xy=in.tracking.estimated_state->velocity_ned.head<2>();
        x.deck_acceleration_xy=command->estimated_deck_acceleration_xy;
        x.previous_control_xy=previous; x.dt_s=kDt;
        if (in.terminal_phase) {mpc.reset(); previous.setZero(); selected=*rule;}
        else {
          result=mpc.solve(x);
          ASSERT_TRUE(result.success); acceleration=result.first_control_xy;
          has_acceleration=true; previous=acceleration;
        }
      }
      auto expected=PositionControl::empty_trajectory_setpoint;
      for (int i=0;i<2;++i) {
        expected.position[i]=selected.position_target_xy[i];
        expected.velocity[i]=(*selected.velocity_feedforward_xy)[i];
        if (has_acceleration) {expected.acceleration[i]=acceleration[i];}
      }
      expected.position[2]=-.6f; expected.velocity[2]=0.f; expected.yaw=0.f;
      const auto actual=bridge.update(in); ASSERT_TRUE(actual); equal_sp(actual->setpoint,expected);
      if (has_acceleration) {
        EXPECT_LT((actual->mpc.first_control_xy-result.first_control_xy).norm(),1e-9);
        EXPECT_LT((actual->mpc.current_relative_state-result.current_relative_state).norm(),1e-12);
        EXPECT_EQ(actual->mpc.warm_start_applied,result.warm_start_applied);
      }
      if (in.terminal_phase && mode!=kModes[0]) {
        EXPECT_FALSE(actual->mpc.solver_called); EXPECT_TRUE(actual->selected_rule_fallback);
        EXPECT_EQ(actual->mpc.status,RelativeMpcStatus::kTerminalPhaseDisengaged);
      }
      target=selected.position_target_xy;
    }
  }
}

TEST(FrozenBaselineBridge, FuturePositionOnlyChangesReferenceAndFutureTwistIsIgnored)
{
  const auto mode=TrackingControlMode::kPredictionInformedReferenceMpc;
  FrozenBaselineBridge a(mode),b(mode),c(mode);
  auto in=fixture(),twist=in,future=in;
  for (auto & p : twist.prediction->points) {
    p.velocity_ned_mps.setConstant(std::numeric_limits<double>::quiet_NaN());
    p.acceleration_ned_mps2.setConstant(1e8); p.angular_velocity_ned_radps.setConstant(1e9);
  }
  future.prediction->points[9].position_ned_m.x() += .03;
  const auto x=a.update(in),y=b.update(twist),z=c.update(future);
  ASSERT_TRUE(x && y && z); equal_sp(x->setpoint,y->setpoint);
  EXPECT_NE(x->setpoint.position[0],z->setpoint.position[0]);
  EXPECT_LT((x->mpc.current_relative_state-z->mpc.current_relative_state).norm(),1e-12);
  EXPECT_LT((x->mpc.first_control_xy-z->mpc.first_control_xy).norm(),1e-9);
  EXPECT_TRUE(x->horizontal.used_prediction_informed_reference);
}

TEST(FrozenBaselineBridge, BadPredictionUsesOriginalCvReferenceFallback)
{
  for (int variant=0;variant<3;++variant) {
    FrozenBaselineBridge bridge(kModes[2]); auto in=fixture();
    if (variant==0) {in.prediction.reset();}
    if (variant==1) {in.prediction->observation_age_s=.201;}
    if (variant==2) {in.prediction->points[9].relative_time_s=.451;}
    const auto x=bridge.update(in); ASSERT_TRUE(x); EXPECT_FALSE(x->horizontal.used_prediction_informed_reference);
    EXPECT_NEAR(x->horizontal.position_target_xy.x(),(*in.tracking.predicted_position_xy).x(),1e-12);
    EXPECT_TRUE(x->mpc.success);
  }
}

TEST(FrozenBaselineBridge, InvalidInputClearsHistoryAndHasNoPlantAdvance)
{
  int rejected=0,advances=0;
  for (const auto mode:kModes) {
    for (int kind=0;kind<9;++kind) {
      FrozenBaselineBridge warm(mode),cold(mode); auto good=fixture();
      for (int k=0;k<5;++k) {ASSERT_TRUE(warm.update(good));}
      auto bad=good;const double nan=std::numeric_limits<double>::quiet_NaN();
      if (kind==0) {bad.tracking.dt_s=0.;}
      if (kind==1) {bad.tracking.dt_s=.051;}
      if (kind==2) {bad.vertical_target_z_ned_m=1e100;}
      if (kind==3) {bad.yaw_rad=nan;}
      if (kind==4) {bad.vertical_velocity_ned_mps=nan;}
      if (kind==5) {bad.tracking.current_target_xy.x()=nan;}
      if (kind==6) {bad.tracking.estimate_age_s=.751;}
      if (kind==7) {bad.tracking.estimated_state->covariance(0,0)=nan;}
      if (kind==8) {bad.tracking.estimated_state.reset();}
      const auto out=warm.update(bad); EXPECT_FALSE(out);if (!out) {++rejected;} else {++advances;}
      const auto actual=warm.update(good),expected=cold.update(good); ASSERT_TRUE(actual && expected);
      equal_sp(actual->setpoint,expected->setpoint);
      EXPECT_LT((actual->mpc.first_control_xy-expected->mpc.first_control_xy).norm(),1e-9);
      warm.reset();const auto reset=warm.update(good); ASSERT_TRUE(reset);equal_sp(reset->setpoint,expected->setpoint);
    }
  }
  EXPECT_EQ(rejected,27);EXPECT_EQ(advances,0);
  auto f=fresh("failures.json");f<<"{\"rejected_inputs\":"<<rejected<<",\"plant_advances\":"<<advances<<"}\n";
}

TEST(FrozenBaselineBridge, PositiveHalfDtKeepsFrozenMpcModelAndWarmHistory)
{
  for (const auto mode:{kModes[1],kModes[2]}) {
    FrozenBaselineBridge bridge(mode),fixed(mode);auto in=fixture();
    for(int k=0;k<5;++k){ASSERT_TRUE(bridge.update(in));ASSERT_TRUE(fixed.update(in));}
    // 原MPC只验证dt>0；离散矩阵仍使用冻结的.05。保留首次失败测试的.025输入。
    in.tracking.dt_s=.025;const auto out=bridge.update(in);ASSERT_TRUE(out);
    in.tracking.dt_s=kDt;const auto expected=fixed.update(in);ASSERT_TRUE(expected);
    EXPECT_TRUE(out->mpc.success);EXPECT_TRUE(out->mpc.warm_start_applied);
    EXPECT_FALSE(out->selected_rule_fallback);EXPECT_FALSE(out->mpc.fallback_required);
    EXPECT_LT((out->mpc.first_control_xy-expected->mpc.first_control_xy).norm(),1e-9);
    EXPECT_TRUE(std::isfinite(out->setpoint.acceleration[0]));
    const auto next=bridge.update(in);ASSERT_TRUE(next && next->mpc.success);
    EXPECT_TRUE(next->mpc.warm_start_applied);
  }
}

TEST(FrozenBaselineBridge, InfeasibleCurrentSpeedSelectsActualParallelRuleAndResetsWarm)
{
  for (const auto mode:{kModes[1],kModes[2]}) {
    FrozenBaselineBridge bridge(mode),cold(mode);auto in=fixture();
    auto parameters=frozen_source_profiles::tracking(mode);
    parameters.mode=TrackingControlMode::kPredictedPositionVelocityFeedforward;
    MovingTargetTrackingController parallel(parameters);
    for(int k=0;k<5;++k){ASSERT_TRUE(bridge.update(in));ASSERT_TRUE(parallel.compute(in.tracking));}
    in.tracking.uav_velocity_xy->x()=10.;
    const auto expected=parallel.compute(in.tracking);ASSERT_TRUE(expected);
    const auto out=bridge.update(in);ASSERT_TRUE(out);
    EXPECT_FALSE(out->mpc.success);EXPECT_TRUE(out->mpc.solver_called);
    EXPECT_TRUE(out->selected_rule_fallback);EXPECT_TRUE(out->mpc.fallback_required);
    EXPECT_EQ(out->mpc.solver_status,"primal infeasible");
    EXPECT_TRUE(std::isnan(out->setpoint.acceleration[0]));
    EXPECT_LT((out->horizontal.position_target_xy-expected->position_target_xy).norm(),1e-12);
    EXPECT_LT((*out->horizontal.velocity_feedforward_xy-*expected->velocity_feedforward_xy).norm(),1e-12);
    in=fixture();const auto next=bridge.update(in),first=cold.update(in);
    ASSERT_TRUE(next && next->mpc.success && first && first->mpc.success);
    EXPECT_FALSE(next->mpc.warm_start_applied);
    EXPECT_LT((next->mpc.first_control_xy-first->mpc.first_control_xy).norm(),1e-9);
  }
}

TerminalSyntheticDeckParameters scene(int id)
{
  TerminalSyntheticDeckParameters p; p.motion=static_cast<TerminalSyntheticDeckMotion>(id);
  if(id==1){p.translation_velocity_ned_mps={.15,-.05,0.};}
  if(id==2){p.heave_amplitude_m=.015;p.heave_angular_frequency_radps=.6;p.heave_phase_rad=.2;}
  if(id==3){p.roll_amplitude_rad=2.*M_PI/180.;p.roll_angular_frequency_radps=.5;p.roll_phase_rad=.1;
    p.pitch_amplitude_rad=1.5*M_PI/180.;p.pitch_angular_frequency_radps=.4;p.pitch_phase_rad=-.2;}
  if(id==4){p.translation_velocity_ned_mps={.1,-.03,0.};p.heave_amplitude_m=.01;
    p.heave_angular_frequency_radps=.5;p.heave_phase_rad=.15;p.roll_amplitude_rad=1.5*M_PI/180.;
    p.roll_angular_frequency_radps=.45;p.roll_phase_rad=.1;p.pitch_amplitude_rad=M_PI/180.;
    p.pitch_angular_frequency_radps=.35;p.pitch_phase_rad=-.15;}
  return p;
}

template<typename V> void values(std::ofstream & f,const V & v)
{
  for(int i=0;i<static_cast<int>(std::size(v));++i){f<<','<<v[i];}
}
void state_record(std::ofstream & f,const std::string & group,int step,const TerminalNominalState & x)
{
  f<<group<<','<<step<<','<<step*.005;values(f,x.position_com_ned_m);values(f,x.velocity_com_ned_mps);
  const auto & q=x.orientation_body_frd_to_ned;f<<','<<q.w()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<'\n';
}

TEST(FrozenBaselineBridge, FifteenCompleteNativeExecutionEpisodesWithPointFeedback)
{
  auto controls=fresh("controls.csv"),plant=fresh("plant.csv"),points=fresh("points.csv"),bridge=fresh("bridge.csv"),metrics=fresh("metrics.csv"),margins=fresh("margins.csv");
  controls<<"group,step,dt,scale,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,spx,spy,spz,svx,svy,svz,sax,say,saz,yaw,yawspeed,ovx,ovy,ovz,oax,oay,oaz,tx,ty,tz,dqw,dqx,dqy,dqz,wx,wy,wz,T,body_tz\n";
  plant<<"group,step,time,px,py,pz,vx,vy,vz,qw,qx,qy,qz\n";
  points<<"group,step,gpx,gpy,gpz,gvx,gvy,gvz,gax,gay,gaz,qw,qx,qy,qz,pwx,pwy,pwz,prevT,px,py,pz,vx,vy,vz,ax,ay,az\n";
  bridge<<"group,step,terminal,called,success,used_rule,status,warm,ex,ey,evx,evy,mpcax,mpcay,bridge_s,native_s,total_s\n";
  metrics<<"group,profile,scene,intervals,small_steps,min_path,min_terminal,max_zoh_error,wall_max,miss50ms\n";
  margins<<"group,step,time";for(int i=0;i<39;++i){margins<<",p"<<i;}for(int i=0;i<42;++i){margins<<",t"<<i;}margins<<'\n';
  const auto parameters=TerminalNominalModel::synthetic_development_parameters();
  for(int profile=0;profile<3;++profile){for(int id=0;id<5;++id){
    const std::string group="profile"+std::to_string(profile)+"_scene"+std::to_string(id);
    FrozenBaselineBridge policy(kModes[profile]);NativePositionRateAdapter native(kScale);
    MotionPredictor cv(frozen_source_profiles::motion());const auto motion=scene(id);
    TerminalNominalState x;x.position_com_ned_m={.04,-.025,-.5};
    x.orientation_body_frd_to_ned=Eigen::Quaterniond(Eigen::AngleAxisd(.005,Eigen::Vector3d::UnitX())*Eigen::AngleAxisd(-.007,Eigen::Vector3d::UnitY()));
    TerminalNominalControl previous{14.715,Eigen::Vector3d::Zero()};
    Eigen::Vector2d target=(x.position_com_ned_m-x.orientation_body_frd_to_ned*parameters.r_bg_body_m).head<2>();
    double min_path=std::numeric_limits<double>::infinity(),min_terminal=min_path,zoh_error=0.,wall_max=0.;int misses=0;
    state_record(plant,group,0,x);
    for(int k=0;k<40;++k){
      const double t=k*kDt;RigidPointKinematics com;
      com.position_ned_m=x.position_com_ned_m;com.velocity_ned_mps=x.velocity_com_ned_mps;
      com.acceleration_ned_mps2=parameters.gravity_mps2*Eigen::Vector3d::UnitZ()-previous.collective_thrust_n/parameters.mass_kg*(x.orientation_body_frd_to_ned*Eigen::Vector3d::UnitZ());
      const auto body=shift_rigid_body_point(com,x.orientation_body_frd_to_ned,
        previous.body_rate_sp_frd_radps,Eigen::Vector3d::Zero(),-parameters.r_bg_body_m);ASSERT_TRUE(body);
      const auto trajectory=TerminalSyntheticDeckTrajectory::generate(motion,t,20260923,1000.,"EXPLICIT_SYNTHETIC_BASELINE_BRIDGE");
      ASSERT_TRUE(TerminalSyntheticDeckTrajectory::validate(trajectory,20260923));
      FrozenBaselineInput in;TargetStateEstimate estimate;estimate.position_ned=trajectory.nodes[0].position_ned_m;
      estimate.velocity_ned=trajectory.nodes[0].velocity_ned_mps;estimate.sample_time_s=1000.+t;
      in.tracking.estimated_state=estimate;in.tracking.predicted_position_xy=cv.predict(estimate,0.)->position_ned.head<2>();
      in.tracking.current_target_xy=target;in.tracking.uav_position_xy=body->position_ned_m.head<2>();
      in.tracking.uav_velocity_xy=body->velocity_ned_mps.head<2>();in.tracking.dt_s=kDt;in.tracking.visual_fresh=true;
      in.terminal_phase=k>=20 && k<30;in.vertical_target_z_ned_m=estimate.position_ned.z()-.6;
      in.vertical_velocity_ned_mps=estimate.velocity_ned.z();DeckMotionPrediction prediction;
      for(int j=0;j<=20;++j){DeckMotionPredictionPoint p;p.relative_time_s=j*kDt;
        p.position_ned_m=trajectory.nodes[j].position_ned_m-body->position_ned_m;prediction.points.push_back(p);}
      in.prediction=prediction;
      NativeExecutionState measured;measured.position_ned_m=body->position_ned_m;measured.velocity_ned_mps=body->velocity_ned_mps;
      measured.acceleration_ned_mps2=body->acceleration_ned_mps2;measured.orientation_body_to_ned=x.orientation_body_frd_to_ned;
      const auto start=std::chrono::steady_clock::now();const auto out=policy.update(in);
      const auto middle=std::chrono::steady_clock::now();ASSERT_TRUE(out)<<group<<'/'<<k;
      const auto applied=native.update(measured,out->setpoint,kDt);const auto end=std::chrono::steady_clock::now();ASSERT_TRUE(applied);
      const double bridge_s=std::chrono::duration<double>(middle-start).count(),native_s=std::chrono::duration<double>(end-middle).count();
      wall_max=std::max(wall_max,bridge_s+native_s);if(bridge_s+native_s>.05){++misses;}
      if(profile>0){EXPECT_EQ(out->mpc.solver_called,!in.terminal_phase);EXPECT_EQ(out->mpc.success,!in.terminal_phase);}
      if(in.terminal_phase){EXPECT_TRUE(std::isnan(out->setpoint.acceleration[0]));}
      points<<group<<','<<k;values(points,com.position_ned_m);values(points,com.velocity_ned_mps);values(points,com.acceleration_ned_mps2);
      const auto & q=x.orientation_body_frd_to_ned;points<<','<<q.w()<<','<<q.x()<<','<<q.y()<<','<<q.z();
      values(points,previous.body_rate_sp_frd_radps);points<<','<<previous.collective_thrust_n;
      values(points,body->position_ned_m);values(points,body->velocity_ned_mps);values(points,body->acceleration_ned_mps2);points<<'\n';
      const auto & sp=out->setpoint;controls<<group<<','<<k<<','<<kDt<<','<<kScale;
      values(controls,measured.position_ned_m);values(controls,measured.velocity_ned_mps);values(controls,measured.acceleration_ned_mps2);
      controls<<','<<q.w()<<','<<q.x()<<','<<q.y()<<','<<q.z();values(controls,sp.position);values(controls,sp.velocity);values(controls,sp.acceleration);
      controls<<','<<sp.yaw<<','<<sp.yawspeed<<','<<applied->local.vx<<','<<applied->local.vy<<','<<applied->local.vz;
      values(controls,applied->local.acceleration);values(controls,applied->local.thrust);values(controls,applied->attitude.q_d);
      values(controls,applied->body_rate_frd_radps);controls<<','<<applied->collective_thrust_n<<','<<applied->attitude.thrust_body[2]<<'\n';
      bridge<<group<<','<<k<<','<<in.terminal_phase<<','<<out->mpc.solver_called<<','<<out->mpc.success<<','<<out->selected_rule_fallback<<','<<static_cast<int>(out->mpc.status)<<','<<out->mpc.warm_start_applied;
      values(bridge,out->mpc.current_relative_state);values(bridge,out->mpc.first_control_xy);bridge<<','<<bridge_s<<','<<native_s<<','<<bridge_s+native_s<<'\n';
      const TerminalNominalControl u{applied->collective_thrust_n,applied->body_rate_frd_radps};
      for(int j=0;j<10;++j){TerminalNominalState next,exact;
        ASSERT_TRUE(TerminalContinuousPlant::step(x,u,parameters,.005,&next));ASSERT_TRUE(TerminalContinuousPlant::exact_zoh(x,u,parameters,.005,&exact));
        const double e=(TerminalNominalModel::pack_state(next)-TerminalNominalModel::pack_state(exact)).cwiseAbs().maxCoeff();zoh_error=std::max(zoh_error,e);EXPECT_LE(e,1e-10);
        x=next;const int step=k*10+j+1;state_record(plant,group,step,x);TerminalContinuousEvaluation evaluation;
        ASSERT_TRUE(TerminalContinuousPlant::evaluate(x,u,previous,parameters,motion,step*.005,&evaluation));
        Eigen::Matrix<double,39,1> pm;Eigen::Matrix<double,42,1> tm;
        ASSERT_TRUE(TerminalNominalModel::path_margins(x,previous,u,evaluation.deck,parameters,&pm));
        ASSERT_TRUE(TerminalNominalModel::terminal_margins(x,u,evaluation.deck,parameters,&tm));
        margins<<group<<','<<step<<','<<step*.005;
        for(int i=0;i<39;++i){EXPECT_NEAR(pm[i],evaluation.path_margins[i],1e-10);margins<<','<<evaluation.path_margins[i];min_path=std::min(min_path,evaluation.path_margins[i]);}
        for(int i=0;i<42;++i){EXPECT_NEAR(tm[i],evaluation.terminal_margins[i],1e-10);margins<<','<<evaluation.terminal_margins[i];min_terminal=std::min(min_terminal,evaluation.terminal_margins[i]);}margins<<'\n';
      }
      target=out->horizontal.position_target_xy;previous=u;
    }
    metrics<<group<<','<<profile<<','<<id<<",40,400,"<<min_path<<','<<min_terminal<<','<<zoh_error<<','<<wall_max<<','<<misses<<'\n';
  }}
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
