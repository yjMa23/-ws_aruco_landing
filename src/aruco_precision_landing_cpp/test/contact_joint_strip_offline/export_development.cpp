// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "joint_strip.hpp"
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace s=aruco_precision_landing_cpp::joint_strip_offline;
namespace c=aruco_precision_landing_cpp::causal_harmonic_offline;
namespace
{
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
std::vector<std::string> split(const std::string & line)
{std::stringstream stream(line);std::vector<std::string> out;std::string field;while (std::getline(stream,field,',')) {out.push_back(field);}return out;}
double number(const std::string & value)
{std::size_t used=0;const double x=std::stod(value,&used);if (used!=value.size() || !std::isfinite(x)) {throw std::runtime_error("nonfinite CSV");}return x;}
std::ofstream fresh(const std::filesystem::path & path)
{if (std::filesystem::exists(path)) {throw std::runtime_error("existing evidence");}std::ofstream out(path);out.exceptions(std::ios::badbit|std::ios::failbit);out<<std::setprecision(17);return out;}
void hash(std::uint64_t & h,double value)
{std::uint64_t bits;std::memcpy(&bits,&value,sizeof(bits));for (int j=0;j<8;++j) {h^=(bits>>(8*j))&255U;h*=1099511628211ULL;}}
std::uint64_t digest(const s::Snapshot & p)
{
  std::uint64_t h=14695981039346656037ULL;
  for (double x:{p.origin,p.first_time,double(p.generation)}) {hash(h,x);}
  for (double x:p.first_body) {hash(h,x);}for (double x:p.first_velocity) {hash(h,x);}
  for (const auto & axis:p.axes) {
    for (double x:{double(axis.harmonic),axis.amplitude,axis.drift,axis.reference,axis.offset,double(axis.visit_remaining)}) {hash(h,x);}
    for (double x:axis.scale) {hash(h,x);}
    for (const auto * list:{&axis.times,&axis.values,&axis.epsilons}) {hash(h,list->size());for (double x:*list) {hash(h,x);}}
    for (const auto & leaf:axis.leaves) {
      for (double x:{leaf.lower,leaf.upper,leaf.frequency,leaf.radius,double(leaf.active)}) {hash(h,x);}
      for (double x:leaf.state.center) {hash(h,x);}for (int i=0;i<6;++i) {for (int j=i;j<6;++j) {hash(h,leaf.state.shape(i,j));}}
      for (double x:leaf.empty_direction) {hash(h,x);}for (double x:{leaf.empty_y,leaf.empty_epsilon,leaf.empty_beta,leaf.empty_k_lower,leaf.empty_k_upper}) {hash(h,x);}
    }
  }
  return h;
}
std::vector<double> values(const s::Point & p)
{
  std::vector<double> out;
  for (int i=0;i<6;++i) {for (int d=0;d<3;++d) {out.push_back(p.native_mean(i,d));}}
  for (int i=0;i<6;++i) {for (int d=0;d<3;++d) {out.push_back(p.bounds[i][d].lo);out.push_back(p.bounds[i][d].hi);}}
  for (const auto * v:{&p.relative_mean.position,&p.relative_mean.velocity,&p.relative_mean.acceleration}) {for (double x:*v) {out.push_back(x);}}
  const auto & q=p.relative_mean.rotation;out.insert(out.end(),{q.w(),q.x(),q.y(),q.z()});
  for (const auto * v:{&p.relative_mean.omega,&p.relative_mean.alpha}) {for (double x:*v) {out.push_back(x);}}
  out.push_back(p.ideal_gap_budget);out.push_back(p.ideal_gap_possible?1.:0.);return out;
}
void parameters(std::ostream & out,const std::string & episode,int tick,const s::Snapshot & p)
{
  for (int i=0;i<6;++i) {const auto & axis=p.axes[i];for (std::size_t j=0;j<axis.leaves.size();++j) {
    const auto & leaf=axis.leaves[j];out<<episode<<','<<tick<<','<<p.origin<<','<<p.first_time;
    for (double x:p.first_body) {out<<','<<x;}for (double x:p.first_velocity) {out<<','<<x;}
    out<<','<<i<<','<<axis.reference<<','<<axis.offset<<','<<axis.amplitude<<','<<axis.drift<<','<<axis.times.size()<<','<<axis.visit_remaining;
    for (double x:axis.scale) {out<<','<<x;}
    out<<','<<j<<','<<leaf.active<<','<<leaf.lower<<','<<leaf.upper<<','<<leaf.frequency<<','<<leaf.radius;
    for (double x:leaf.state.center) {out<<','<<x;}for (int a=0;a<6;++a) {for (int b=a;b<6;++b) {out<<','<<leaf.state.shape(a,b);}}
    for (double x:leaf.empty_direction) {out<<','<<x;}for (double x:{leaf.empty_y,leaf.empty_epsilon,leaf.empty_beta,leaf.empty_k_lower,leaf.empty_k_upper}) {out<<','<<x;}out<<'\n';
  }}
}
}

/** @brief 同原development20/3005因果重放；stream存21锚与全快照摘要，不计算/声称全密矩阵。 */
int main(int argc,char ** argv)
{
  try {
    if (argc!=4) {throw std::runtime_error("observations.csv new-output-dir prefixes|stream required");}
    const bool prefix=std::string(argv[3])=="prefixes";if (!prefix && std::string(argv[3])!="stream") {throw std::runtime_error("invalid mode");}
    std::ifstream input(argv[1]);if (!input || !std::filesystem::create_directory(argv[2])) {throw std::runtime_error("new directory/input required");}
    const std::filesystem::path dir(argv[2]);auto out=fresh(dir/"predictions.csv"),journal=fresh(dir/"journal.csv"),params=fresh(dir/"parameters.csv");
    out<<"episode,tick,origin,tau,motion_valid";for (int i=0;i<75;++i) {out<<",v"<<i;}out<<'\n';
    params<<"episode,tick,origin,first_time,p0x,p0y,p0z,v0x,v0y,v0z,axis,reference,offset,amplitude,drift,samples,visit_remaining";
    for (int i=0;i<6;++i) {params<<",scale"<<i;}params<<",leaf,active,lo,hi,frequency,radius";
    for (int i=0;i<6;++i) {params<<",c"<<i;}for (int i=0;i<6;++i) {for (int j=i;j<6;++j) {params<<",Q"<<i<<j;}}
    for (int i=0;i<6;++i) {params<<",empty_a"<<i;}params<<",empty_y,empty_epsilon,empty_beta,empty_klo,empty_khi\n";
    journal<<"episode,tick,origin,available,status,generation";for (int i=0;i<6;++i) {journal<<",samples"<<i;}for (int i=0;i<6;++i) {journal<<",leaves"<<i;}for (int i=0;i<5;++i) {journal<<",cut_status"<<i;}
    journal<<",snapshot_valid,evaluated,points,digest,update_s,snapshot_s,predict_s,serialize_s,write_s,through_export_s,H\n";
    std::string line,episode;std::getline(input,line);if (split(line).size()!=20) {throw std::runtime_error("input schema required");}
    s::Estimator estimator;int next=0,rows=0,episodes=0,valid=0,selected_valid=0,numerical=0,evaluated=0;std::array<std::size_t,6> samples{},leaves{};std::uint64_t generation=0;
    std::vector<double> horizons;for (int k=0;k<=(prefix?200:20);++k) {horizons.push_back(k/double(prefix?200:20));}
    while (std::getline(input,line)) {
      const auto begin=Clock::now();const auto f=split(line);if (f.size()!=20 || f[1]!="development") {throw std::runtime_error("development only");}
      if (episode!=f[0]) {if (!episode.empty() && next!=601) {throw std::runtime_error("incomplete episode");}episode=f[0];next=0;estimator=s::Estimator();samples.fill(0);leaves.fill(0);generation=0;++episodes;}
      const int tick=int(number(f[4]));if (tick!=next++ || tick>600) {throw std::runtime_error("noncontiguous episode");}
      const double now=number(f[5]);const int available=int(number(f[6]));if (available!=0 && available!=1) {throw std::runtime_error("invalid availability");}
      c::Observation observation;observation.time_s=now;Eigen::Vector3d velocity;
      for (int i=0;i<3;++i) {observation.relative_position[i]=number(f[7+i]);observation.body_position[i]=number(f[14+i]);velocity[i]=number(f[17+i]);}
      observation.deck_rotation=Eigen::Quaterniond(number(f[10]),number(f[11]),number(f[12]),number(f[13]));
      s::UpdateReport report;int status=-1;
      if (available) {
        report=estimator.update(observation,velocity,now);status=int(report.status);generation=report.generation;
        if (report.status==s::Status::kAccepted || report.status==s::Status::kYawRecaptured) {samples=report.samples;leaves=report.retained;}else {++numerical;}
      }
      const double update_s=elapsed(begin);const auto start_snapshot=Clock::now();const auto snapshot=estimator.snapshot(now);const double snapshot_s=elapsed(start_snapshot);
      const bool selected=tick==100 || tick==300 || tick==400 || tick==600,evaluate=!prefix || selected;
      const auto start_predict=Clock::now();std::optional<std::vector<s::Point>> points;
      if (evaluate && snapshot) {c::Anchor anchor;anchor.time_s=now;anchor.position=observation.body_position;anchor.velocity=velocity;points=s::Estimator::predict(*snapshot,horizons,anchor);if (!points) {++numerical;}}
      const double predict_s=elapsed(start_predict);const auto start_serialize=Clock::now();std::ostringstream buffer,model;buffer<<std::setprecision(17);model<<std::setprecision(17);
      const std::uint64_t state_digest=snapshot?digest(*snapshot):0;
      if (points) {
        ++valid;if (selected) {++selected_valid;parameters(model,episode,tick,*snapshot);}
        for (const auto & point:*points) {buffer<<episode<<','<<tick<<','<<now<<','<<point.tau<<','<<point.relative_mean.grid_motion_valid;for (double x:values(point)) {buffer<<','<<x;}buffer<<'\n';}
      }
      const double serialize_s=elapsed(start_serialize);const auto start_write=Clock::now();out<<buffer.str();params<<model.str();out.flush();params.flush();const double write_s=elapsed(start_write),through=elapsed(begin);
      journal<<episode<<','<<tick<<','<<now<<','<<available<<','<<status<<','<<generation;for (auto x:samples) {journal<<','<<x;}for (auto x:leaves) {journal<<','<<x;}for (auto x:report.cuts) {journal<<','<<x;}
      journal<<','<<bool(snapshot)<<','<<evaluate<<','<<(points?points->size():0)<<','<<state_digest<<','<<update_s<<','<<snapshot_s<<','<<predict_s<<','<<serialize_s<<','<<write_s<<','<<through<<",0\n";journal.flush();++rows;evaluated+=evaluate;
    }
    std::cout<<"rows="<<rows<<" episodes="<<episodes<<" evaluated="<<evaluated<<" valid="<<valid<<" selected_valid="<<selected_valid<<" numerical="<<numerical<<" H=0; no calibration/controller/plant\n";
    return rows==3005 && episodes==5 && next==601 && selected_valid==20 && numerical==0?0:1;
  } catch (const std::exception & error) {std::cerr<<error.what()<<'\n';return 1;}
}
