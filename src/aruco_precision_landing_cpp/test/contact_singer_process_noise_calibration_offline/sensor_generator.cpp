// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include "aruco_precision_landing_cpp/terminal_synthetic_deck_trajectory.hpp"
using namespace aruco_precision_landing_cpp;
namespace
{
std::vector<std::string> cells(const std::string & line){std::vector<std::string> out;std::istringstream stream(line);std::string value;while(std::getline(stream,value,',')){out.push_back(value);}return out;}
std::ofstream fresh(const std::filesystem::path & p){if(std::filesystem::exists(p)){throw std::runtime_error("existing sensor evidence");}std::ofstream out(p);out.exceptions(std::ios::badbit|std::ios::failbit);out<<std::setprecision(17);return out;}
int integer(const std::string & s){std::size_t used=0;const int n=std::stoi(s,&used);if(used!=s.size()){throw std::runtime_error("invalid integer argument");}return n;}
/** @brief 只在sensor进程使用真值，原MT整数流/噪声/失效模式；不创建预测或控制。 */
void generate(const std::map<std::string,std::string> & args)
{
 const auto role=args.at("--role");const bool development=role=="development";if(!development&&role!="calibration"&&role!="test"){throw std::runtime_error("unregistered sensor role");}const int scene=integer(args.at("--scene")),replica=integer(args.at("--replica"));const int replica_max=role=="calibration"?99:role=="test"?100:1;if(scene<0||scene>4||replica<1||replica>replica_max){throw std::runtime_error("unregistered scene/replica");}
 const std::array<std::string,5> names{"static","constant","heave","rollpitch","combined"};std::ifstream input(args.at("--profiles"));std::string header,line;if(!std::getline(input,header)||header!="episode,split,scene,seed,vx,vy,vz,heave_amp,heave_freq,heave_phase,roll_amp,roll_freq,roll_phase,pitch_amp,pitch_freq,pitch_phase,dropout_phase"){throw std::runtime_error("canonical profile schema");}std::array<std::vector<std::string>,5> profiles;
 for(int i=0;i<5;++i){if(!std::getline(input,line)){throw std::runtime_error("profile count");}profiles[i]=cells(line);if(profiles[i].size()!=17||profiles[i][2]!=names[i]||profiles[i][1]!="development"){throw std::runtime_error("profile identity/order");}}if(std::getline(input,line)){throw std::runtime_error("extra profile");}const auto & row=profiles[scene];
 const auto number=[&](int k){std::size_t n=0;double x=std::stod(row[k],&n);if(n!=row[k].size()||!std::isfinite(x)){throw std::runtime_error("invalid profile number");}return x;};TerminalSyntheticDeckParameters p;p.motion=static_cast<TerminalSyntheticDeckMotion>(scene);p.translation_velocity_ned_mps={number(4),number(5),number(6)};p.heave_amplitude_m=number(7);p.heave_angular_frequency_radps=number(8);p.heave_phase_rad=number(9);p.roll_amplitude_rad=number(10);p.roll_angular_frequency_radps=number(11);p.roll_phase_rad=number(12);p.pitch_amplitude_rad=number(13);p.pitch_angular_frequency_radps=number(14);p.pitch_phase_rad=number(15);
 const unsigned base=development?1100000000U:role=="calibration"?1510000000U:1610000000U;const unsigned seed=base+scene*100000U+replica;const std::string episode=(development?"controller_development_":"singer_"+role+"_")+names[scene]+"_"+std::to_string(seed);std::mt19937 rng(seed);const unsigned phase=rng()%31;const std::filesystem::path dir(args.at("--output"));if(!std::filesystem::create_directory(dir)){throw std::runtime_error("new sensor directory required");}auto observations=fresh(dir/"observations.csv"),episodes=fresh(dir/"episodes.csv"),config=fresh(dir/"config.json");
 episodes<<header<<'\n'<<episode<<','<<role<<','<<names[scene]<<','<<seed;for(int i=4;i<16;++i){episodes<<','<<row[i];}episodes<<','<<phase<<'\n';config<<"{\"schema\":\"fresh-process-noise-sensor-only-v1\",\"role\":\""<<role<<"\",\"scene\":\""<<names[scene]<<"\",\"seed\":"<<seed<<",\"duration_s\":30,\"dt_s\":0.05,\"ticks\":601,\"dropout_phase\":"<<phase<<",\"position_noise_std_m\":[0.01,0.01,0.015],\"rotation_vector_noise_std_rad\":0.003,\"prediction_or_control_generated\":false,\"GT_sensor_only\":true}\n";
 observations<<"episode,split,scene,seed,tick,time_s,available,rel_px,rel_py,rel_pz,qw,qx,qy,qz,uav_px,uav_py,uav_pz,uav_vx,uav_vy,uav_vz\n";
 const auto noise=[&](double sigma){return std::sqrt(3.)*sigma*(2.*(double(rng())+.5)/4294967296.-1.);};const auto vector=[&](const Eigen::Vector3d & v){for(int k=0;k<3;++k){observations<<','<<v[k];}};
 for(int tick=0;tick<=600;++tick){double t=tick*.05;const auto truth=TerminalSyntheticDeckTrajectory::generate(p,t,1,1000.,"sensor_only").nodes.front();const Eigen::Vector3d body(.2*t,-.1*t,-5.),velocity(.2,-.1,0.),n{noise(.01),noise(.01),noise(.015)},angle{noise(.003),noise(.003),noise(.003)};const double norm=angle.norm();const auto perturb=norm<1e-12?Eigen::Quaterniond::Identity():Eigen::Quaterniond(Eigen::AngleAxisd(norm,angle/norm));const auto q=perturb*truth.orientation_deck_up_to_ned;int loss=tick%300;bool available=(tick+phase)%31>=2&&!(loss>=120&&loss<=128)&&!(loss>=200&&loss<=246);observations<<episode<<','<<role<<','<<names[scene]<<','<<seed<<','<<tick<<','<<1000.+t<<','<<available;vector(truth.position_ned_m-body+n);observations<<','<<q.w()<<','<<q.x()<<','<<q.y()<<','<<q.z();vector(body);vector(velocity);observations<<'\n';}
 observations.close();episodes.close();config.close();std::cout<<episode<<" complete 601 sensor-only observations\n";
}
}
int main(int argc,char ** argv){try{if(argc!=11){throw std::runtime_error("--profiles FILE --role calibration|test --scene 0..4 --replica N --output NEW_DIR");}std::map<std::string,std::string> args;for(int i=1;i<argc;i+=2){if(!args.emplace(argv[i],argv[i+1]).second){throw std::runtime_error("duplicate argument");}}generate(args);return 0;}catch(const std::exception & e){std::cerr<<e.what()<<'\n';return 1;}}
