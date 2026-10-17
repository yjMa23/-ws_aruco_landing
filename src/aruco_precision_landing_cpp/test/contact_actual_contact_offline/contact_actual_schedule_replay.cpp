// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "../contact_postcapture_offline/contact_postcapture_evaluator.hpp"
using namespace aruco_precision_landing_cpp;
namespace
{
using V13=Eigen::Matrix<double,13,1>;
void require(bool ok,const std::string & reason){if(!ok){throw std::runtime_error(reason);}}
template<class V> void read(std::istream & in,V & x){for(int j=0;j<x.size();++j){in>>x[j];}require(bool(in),"schedule numeric input");}
template<class V> void json(std::ostream & out,const V & x){out<<'[';for(int j=0;j<x.size();++j){if(j){out<<',';}out<<x[j];}out<<']';}
TerminalNominalControl control(const Eigen::Vector4d & u){return {u[0],u.tail<3>()};}
}
/** @brief 从原初态消费冻结actual hold时间表，保存全小步及守恒事实；不运行controller或重选控制。 */
int main(int argc,char ** argv)
{
  try{
    require(argc==4,"usage: schedule-input output-directory macro-step");
    const double h=std::stod(argv[3]);require(h==.0005||h==.00025,"only preregistered h2/h4");
    const std::filesystem::path output(argv[2]);require(!std::filesystem::exists(output),"output exists");std::filesystem::create_directories(output);
    std::ifstream input(argv[1]);V13 initial;read(input,initial);Eigen::Matrix<double,33,1> parameters;read(input,parameters);Eigen::Matrix<double,5,1> contact_values;read(input,contact_values);
    Eigen::Vector4d initial_u,initial_old;read(input,initial_u);read(input,initial_old);std::uint64_t epoch;int holds;input>>epoch>>holds;require(bool(input)&&epoch>0&&holds>0,"schedule header");
    const auto model=TerminalNominalModel::synthetic_development_parameters();const PostcaptureParameters contact;
    require(parameters==TerminalNominalModel::pack_parameters(model),"original model mismatch");
    Eigen::Matrix<double,5,1> expected;expected<<contact.stiffness_npm,contact.damping_ns_pm,contact.friction,contact.tangent_epsilon_mps,contact.rate_time_constant_s;require(contact_values==expected,"original contact mismatch");
    const TerminalSyntheticDeckParameters motion;
    PostcaptureState state;state.physical.position_com_ned_m=initial.head<3>();state.physical.velocity_com_ned_mps=initial.segment<3>(3);state.physical.orientation_body_frd_to_ned={initial[6],initial[7],initial[8],initial[9]};state.omega_body_radps=initial.tail<3>();
    PostcaptureEvaluation begin;require(ContactPostcaptureEvaluator::evaluate(state,control(initial_u),control(initial_old),model,contact,motion,0.,&begin),"initial evaluation");
    const Eigen::Vector3d initial_momentum=state.physical.orientation_body_frd_to_ned*(model.inertia_com_body_kgm2*state.omega_body_radps);
    V13 integral=V13::Zero();Eigen::Vector3d jumps=Eigen::Vector3d::Zero();double work=0.,time=1000.,first=-1.,dwell=0.,settled=-1.,max_energy=0.,max_linear=0.,max_angular=0.,local=0.;bool rebound=false;int count=0;
    PostcaptureDwellExclusion evidence(0.);std::ofstream dwell_points(output/"dwell_points.csv");dwell_points<<std::setprecision(17)<<"time_s,quiet\n";
    const auto record_point=[&](double t,std::optional<bool> quiet){evidence.observe(t,quiet);dwell_points<<t<<","<<(quiet?int(*quiet):-1)<<"\n";};
    record_point(0.,ContactPostcaptureEvaluator::sampled_quiet(false,begin,model));
    std::ofstream steps(output/"steps.csv");steps.exceptions(std::ios::badbit|std::ios::failbit);steps<<std::setprecision(17)<<"time,stage,contacted,first,event_time,fn0,fn1,fn2,fn3,minimum_gap,local_ratio";
    for(int j=0;j<13;++j){steps<<",x"<<j;}for(int j=0;j<13;++j){steps<<",integral"<<j;}steps<<'\n';
    for(int hold=0;hold<holds;++hold){
      int stage;double a,b,cache_time;std::uint64_t adoption;std::string producer;Eigen::Vector4d uv,ov;
      input>>stage>>a>>b>>adoption>>cache_time;read(input,uv);read(input,ov);input>>producer;require(bool(input)&&stage==hold+1&&std::abs(a-time)<1e-10&&b>=a,"hold continuity");
      const auto u=control(uv),old=control(ov);
      require(ContactPostcaptureEvaluator::valid_identity({epoch,epoch,adoption,producer,cache_time,cache_time,a}),"actual cache identity");
      while(time<b-1e-12){
        const double end=std::min(b,1000.+(std::llround((time-1000.)/h)+1)*h),dt=end-time;require(dt>0.,"integer grid");
        if(!state.contacted){
          const auto wa=state.omega_body_radps,wb=u.body_rate_sp_frd_radps;
          jumps+=state.physical.orientation_body_frd_to_ned*(model.inertia_com_body_kgm2*(wb-wa));work+=.5*(wb.dot(model.inertia_com_body_kgm2*wb)-wa.dot(model.inertia_com_body_kgm2*wa));state.omega_body_radps=wb;
        }
        PostcaptureStep step;require(ContactPostcaptureEvaluator::step(state,u,old,model,contact,motion,time-1000.,dt,&step),"physical step at "+std::to_string(time)+": "+step.failure);
        const auto contact_seconds=ContactPostcaptureEvaluator::sampled_contact_duration_s(step,dt);require(bool(contact_seconds),"invalid contact time split");
        integral+=step.integrals;state=step.next;PostcaptureEvaluation e;require(ContactPostcaptureEvaluator::evaluate(state,u,old,model,contact,motion,end-1000.,&e),"endpoint evaluation");
        max_energy=std::max(max_energy,std::abs(e.energy_j-begin.energy_j-integral[10]-integral[11]+integral[12]-work));
        max_linear=std::max(max_linear,(model.mass_kg*(state.physical.velocity_com_ned_mps-initial.segment<3>(3))-integral.segment<3>(4)).cwiseAbs().maxCoeff());
        max_angular=std::max(max_angular,(state.physical.orientation_body_frd_to_ned*(model.inertia_com_body_kgm2*state.omega_body_radps)-initial_momentum-integral.segment<3>(7)-jumps).cwiseAbs().maxCoeff());local=std::max(local,step.max_local_ratio);
        require(max_energy<=.001&&max_linear<=2e-9&&max_angular<=2e-5&&local<=1.&&step.exact_error<=1e-10,"original conservation budget");
        if(step.first_contact){first=1000.+step.event_time_s;}
        const auto quiet_sample=ContactPostcaptureEvaluator::sampled_quiet(state.contacted,e,model);const bool quiet=quiet_sample.value_or(false);
        if(step.dwell_points.empty()){record_point(end-1000.,quiet_sample);}
        else{for(const auto & point:step.dwell_points){record_point(point.time_s,point.quiet);}}
        double gap=INFINITY,normal=-INFINITY;
        for(int j=0;j<4;++j){gap=std::min(gap,e.rho[j].z());normal=std::max(normal,e.relative_velocity[j].z());}
        // 首触之前的子段不能计入驻留；该统计仍只是小步采样定义，不是连续区间证书。
        dwell=quiet?dwell+*contact_seconds:0.;if(settled<0.&&dwell>=.10-1e-12){settled=end;}
        rebound=rebound||(state.contacted&&e.normal_force_n.sum()==0.&&gap>1e-7&&normal>0.);
        steps<<end<<','<<stage<<','<<state.contacted<<','<<step.first_contact<<','<<step.event_time_s;
        for(int j=0;j<4;++j){steps<<','<<e.normal_force_n[j];}steps<<','<<gap<<','<<step.max_local_ratio;
        const auto packed=ContactPostcaptureEvaluator::pack(state);for(int j=0;j<13;++j){steps<<','<<packed[j];}for(int j=0;j<13;++j){steps<<','<<integral[j];}steps<<'\n';time=end;++count;
      }
    }
    std::string extra;require(!(input>>extra),"trailing schedule data");steps.close();std::ofstream summary(output/"summary.json");summary<<std::setprecision(17)<<"{\"h\":"<<h<<",\"steps\":"<<count<<",\"end_time\":"<<time<<",\"first_contact\":"<<first<<",\"rebound\":"<<rebound<<",\"settled\":"<<(settled>=0.)<<",\"settled_at\":"<<settled<<",\"final\":";json(summary,ContactPostcaptureEvaluator::pack(state));summary<<",\"integral\":";json(summary,integral);summary<<",\"ideal_jump_impulse\":";json(summary,jumps);summary<<",\"ideal_jump_work\":"<<work<<",\"maximum_energy_error\":"<<max_energy<<",\"maximum_linear_error\":"<<max_linear<<",\"maximum_angular_error\":"<<max_angular<<",\"maximum_local_ratio\":"<<local;
    const auto upper=evidence.upper_bound_s(time-1000.);summary<<",\"continuous_dwell_upper_s\":";if(upper){summary<<*upper;}else{summary<<"null";}
    summary<<",\"continuous_dwell_excluded\":"<<(upper&&*upper<.10)<<",\"continuous_dwell_qualified\":false";
    summary<<",\"landing_success\":null,\"controller_rerun\":false}\n";summary.close();require(bool(summary),"summary I/O");std::cout<<"Frozen actual schedule replayed "<<count<<" physical steps; first contact "<<std::setprecision(17)<<first<<"; settled "<<(settled>=0.)<<'\n';return 0;
  }catch(const std::exception & e){std::cerr<<e.what()<<'\n';return 1;}
}
