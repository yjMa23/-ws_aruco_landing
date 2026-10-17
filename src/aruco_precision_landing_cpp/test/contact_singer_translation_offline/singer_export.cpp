// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <iostream>
#include "singer_translation.hpp"
using namespace aruco_precision_landing_cpp;
#include "export_support.hpp"
int main(int argc,char ** argv)
{
 try{
  if(argc!=2){throw std::runtime_error("expected preregistered model index 0..5");}const std::string arg=argv[1];if(arg.size()!=1||arg[0]<'0'||arg[0]>'5'){throw std::runtime_error("invalid model index");}const int model=arg[0]-'0';auto trace=fresh("filter_trace.csv");trace<<"scene,tick,time,status,anchor";
  for(int axis=0;axis<3;++axis){for(const auto * name:{"p","v","a"}){trace<<','<<name<<axis;}for(int i=0;i<3;++i){for(int j=0;j<3;++j){trace<<",P"<<axis<<i<<j;}}}trace<<",baseline_s,model_s,through_output_s,H,scope\n";
  std::cout<<std::setprecision(17)<<"episode,split,scene,seed,tick,origin_time_s,valid,update_status,observation_age_s,legacy_trusted_horizon_s,tau_s,legacy_trusted,px,py,pz,vx,vy,vz,ax,ay,az,qw,qx,qy,qz,wx,wy,wz,alphax,alphay,alphaz\n";int count=0;
  const std::array<const char *,5> names{"static","constant","heave","rollpitch","combined"};
  for(int scene=0;scene<5;++scene){singer_translation::Stream stream(source(),scene,singer_translation::kTimes[model]);for(const auto & raw:source().episode(scene)){
   const auto start=std::chrono::steady_clock::now();const auto r=stream.next(raw);const auto & f=r.baseline;
   if(f.raw_prediction_valid!=raw.raw_prediction_valid||f.update_status!=raw.update_status||f.coarse.size()!=raw.coarse.size()){throw std::runtime_error("base identity/status differs from original");}
   for(std::size_t i=0;i<f.coarse.size();++i){if(observed_prediction_offline::difference(f.coarse[i],raw.coarse[i])!=0.){throw std::runtime_error("base differs from original forecast");}}
   output(std::cout,f,r.candidate,names[scene]);if(!std::cout){throw std::runtime_error("CSV output failed");}const auto & filter=stream.filter();trace<<scene<<','<<f.tick<<','<<f.origin_time<<','<<f.update_status<<','<<filter.anchor();
   for(int axis=0;axis<3;++axis){for(int i=0;i<3;++i){trace<<','<<filter.state()[axis][i];}for(int i=0;i<3;++i){for(int j=0;j<3;++j){trace<<','<<filter.covariance()[axis](i,j);}}}
   trace<<','<<r.baseline_s<<','<<r.model_s<<','<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<",0,NOT_CALIBRATED\n";++count;
  }}if(count!=3005){throw std::runtime_error("incomplete original source");}trace.close();std::cout.flush();std::cerr<<"Complete original 3005 development frames, model "<<model<<", H0/NOT_CALIBRATED\n";return 0;
 }catch(const std::exception & e){std::cerr<<e.what()<<'\n';return 1;}
}
