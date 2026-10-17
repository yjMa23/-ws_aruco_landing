// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include "../contact_singer_source_offline/singer_source.hpp"
namespace ss=aruco_precision_landing_cpp::singer_source;
// 本实验事件为全部21格；冻结Producer仍计算201均值，内部dense不是本实验记录输出。
namespace
{
std::ofstream fresh(const std::filesystem::path & p,bool binary=false)
{
 if(std::filesystem::exists(p)){throw std::runtime_error("output already exists");}std::ofstream out(p,binary?(std::ios::out|std::ios::binary):std::ios::out);out.exceptions(std::ios::badbit|std::ios::failbit);out<<std::setprecision(17);return out;
}
void record(std::ostream & out,unsigned tick,const std::vector<observed_prediction_offline::Mean> & means)
{
 const std::array<std::uint32_t,2> header{tick,static_cast<std::uint32_t>(means.size())};out.write(reinterpret_cast<const char *>(header.data()),sizeof(header));
 for(const auto & m:means){const std::array<double,20> values{m.tau,m.p.x(),m.p.y(),m.p.z(),m.v.x(),m.v.y(),m.v.z(),m.a.x(),m.a.y(),m.a.z(),m.q.w(),m.q.x(),m.q.y(),m.q.z(),m.w.x(),m.w.y(),m.w.z(),m.alpha.x(),m.alpha.y(),m.alpha.z()};out.write(reinterpret_cast<const char *>(values.data()),sizeof(values));}
}
}
int main(int argc,char ** argv)
{
 try{
  if(argc!=5||std::string(argv[1])!="--input"||std::string(argv[3])!="--output"){throw std::runtime_error("--input OBSERVATIONS --output NEW_DIR required");}static_assert(sizeof(double)==8&&std::numeric_limits<double>::is_iec559,"IEEE754 binary64 required");const std::uint16_t endian=1;if(*reinterpret_cast<const unsigned char *>(&endian)!=1){throw std::runtime_error("little-endian required");}
  std::ifstream input(argv[2]);std::string line;if(!input||!std::getline(input,line)||line!="episode,split,scene,seed,tick,time_s,available,rel_px,rel_py,rel_pz,qw,qx,qy,qz,uav_px,uav_py,uav_pz,uav_vx,uav_vy,uav_vz"){throw std::runtime_error("observation schema mismatch");}
  const std::filesystem::path directory(argv[4]);if(!std::filesystem::create_directory(directory)){throw std::runtime_error("new output directory required");}auto coarse=fresh(directory/"coarse.bin",true),meta=fresh(directory/"frame_meta.csv"),timing=fresh(directory/"timing.csv");coarse<<"SINGER_COARSE_V1\n";meta<<"episode,split,scene,seed,epoch,tick,time,status,valid,age,accepted_count,supported,H,scope\n";timing<<"frame,input_parse_s,producer_s,through_output_s,through_cost_record_s\n";
  std::unique_ptr<ss::Producer> producer;std::set<std::string> finished;std::string current,split,scene;unsigned seed=0;std::uint64_t epoch=0;int frames=0,episode_frames=0;std::size_t coarse_points=0,dense_points=0;
  while(true){const auto start=std::chrono::steady_clock::now();if(!std::getline(input,line)){break;}std::istringstream stream(line);std::vector<std::string> fields;std::string value;while(std::getline(stream,value,',')){fields.push_back(value);}if(fields.size()!=20){throw std::runtime_error("observation count");}
   const auto number=[&](int i){std::size_t end=0;double x=std::stod(fields[i],&end);if(end!=fields[i].size()||!std::isfinite(x)){throw std::runtime_error("invalid observation numeric field");}return x;};const auto integer=[&](int i,double max){double x=number(i);if(x<0.||x>max||x!=std::floor(x)){throw std::runtime_error("invalid integer observation");}return x;};const unsigned row_seed=static_cast<unsigned>(integer(3,4294967295.));ss::Input sample;sample.episode=fields[0];sample.seed=row_seed;sample.tick=static_cast<int>(integer(4,600.));sample.sequence=sample.tick+1;sample.origin=number(5);sample.available=integer(6,1.);sample.relative_pose.translation={number(7),number(8),number(9)};sample.relative_pose.rotation=Eigen::Quaterniond(number(10),number(11),number(12),number(13));sample.image_body_position={number(14),number(15),number(16)};for(int i=17;i<20;++i){number(i);}
   if(sample.episode!=current){if(!current.empty()){if(episode_frames!=601){throw std::runtime_error("incomplete episode");}finished.insert(current);}if(finished.count(sample.episode)||fields[1].empty()||fields[2].empty()){throw std::runtime_error("invalid episode identity");}current=sample.episode;split=fields[1];scene=fields[2];seed=row_seed;episode_frames=0;++epoch;producer=std::make_unique<ss::Producer>(current,seed,epoch);}
   if(split!=fields[1]||scene!=fields[2]){throw std::runtime_error("episode metadata changed");}sample.epoch=epoch;const auto parsed=std::chrono::steady_clock::now();const auto frame=producer->next(sample);const auto calculated=std::chrono::steady_clock::now();record(coarse,sample.tick,frame.coarse);meta<<current<<','<<split<<','<<scene<<','<<seed<<','<<epoch<<','<<sample.tick<<','<<sample.origin<<','<<frame.status<<','<<frame.valid<<','<<frame.age<<','<<frame.accepted_count<<','<<frame.supported<<",0,NOT_CALIBRATED\n";const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();timing<<frames<<','<<std::chrono::duration<double>(parsed-start).count()<<','<<std::chrono::duration<double>(calculated-parsed).count()<<','<<wall;timing<<','<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<'\n';++frames;++episode_frames;coarse_points+=frame.coarse.size();dense_points+=frame.dense.size();
  }
  if(frames==0||episode_frames!=601){throw std::runtime_error("empty or incomplete source");}coarse.close();meta.close();timing.close();auto summary=fresh(directory/"summary.json");summary<<"{\"frames\":"<<frames<<",\"episodes\":"<<epoch<<",\"coarse_points\":"<<coarse_points<<",\"transient_dense_points\":"<<dense_points<<",\"H\":0,\"scope\":\"NOT_CALIBRATED\",\"GT_into_producer\":false,\"sensor_data_generated_by_this_process\":false,\"recorded_grid_points\":21}\n";std::cout<<"Complete "<<frames<<" causal observation frames, H0; binary output recorded in-period, compression absent\n";return 0;
 }catch(const std::exception & e){std::cerr<<e.what()<<'\n';return 1;}
}
