// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "fixed_leaf.hpp"
#include "../contact_joint_strip_offline/interval.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
namespace f=aruco_precision_landing_cpp::incremental_halfspace_offline;
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
void number(double x) {if(std::isfinite(x)) {std::cout<<x;}else {std::cout<<"null";}}
void array(const std::vector<double> & v)
{std::cout<<'[';for(std::size_t i=0;i<v.size();++i) {if(i) {std::cout<<',';}number(v[i]);}std::cout<<']';}
void result(const f::solver::Result & r)
{
  std::cout<<"\"bound\":";number(r.final_bound);std::cout<<",\"sparse_bound\":";number(r.certificate.bound);
  std::cout<<",\"rows\":[";for(int k=0;k<r.certificate.size;++k) {if(k) {std::cout<<',';}std::cout<<r.certificate.rows[k];}
  std::cout<<"],\"weights\":[";for(int k=0;k<r.certificate.size;++k) {if(k) {std::cout<<',';}number(r.certificate.weights[k]);}
  std::cout<<"],\"stop\":"<<static_cast<int>(r.stop)<<",\"pivots\":"<<r.pivots<<",\"initial\":"<<r.initial<<",\"backend\":";
  if(!r.backend_attempted) {std::cout<<"null";}else {
    const auto & b=r.backend;std::cout<<"{\"valid\":"<<(b.valid?"true":"false")<<",\"status\":"<<b.status<<",\"iterations\":"<<b.iterations<<",\"bound\":";number(b.certified_bound);std::cout<<",\"dual\":";array(b.dual);std::cout<<",\"primal\":";array(b.primal);std::cout<<",\"prepare_s\":"<<b.prepare_s<<",\"solve_s\":"<<b.solve_s<<",\"certify_s\":"<<b.certify_s<<",\"total_s\":"<<b.total_s<<'}';
  }
  std::cout<<",\"used_backend\":"<<(r.used_backend?"true":"false")<<",\"cache_s\":"<<r.cache_s<<",\"basis_s\":"<<r.basis_s<<",\"scan_s\":"<<r.scan_s<<",\"pivot_s\":"<<r.pivot_s<<",\"certify_s\":"<<r.certify_s<<",\"backend_whole_s\":"<<r.backend_whole_s<<",\"total_s\":"<<r.total_s;
}
int main()
{
  try {
    std::cout<<std::setprecision(17);std::array<std::unique_ptr<f::FixedLeaf>,6> leaves;double last_visible=0.;int last_episode=-1;
    for(int frame=0;frame<3005;++frame) {
      const auto start=Clock::now();int episode,tick,available,recapture;double time;std::array<double,6> value,error;
      if(!(std::cin>>episode>>tick>>time>>available>>recapture) || episode!=frame/601 || tick!=frame%601 ||
        (available!=0 && available!=1) || (recapture!=0 && recapture!=1)) {throw std::invalid_argument("invalid frame header");}
      for(auto * a:{&value,&error}) {for(double & x:*a) {if(!(std::cin>>x)) {throw std::invalid_argument("invalid frame value");}}}
      const bool new_episode=episode!=last_episode;if(new_episode) {for(auto & p:leaves) {p.reset();}last_episode=episode;}
      const auto source=Clock::now();
      if(available) {
        using I=aruco_precision_landing_cpp::joint_strip_offline::Interval;
        const bool expected=leaves[0] && (I(4.)*(I(time)-I(last_visible))+I(.020)).hi>=0x1.921fb54442d18p+1;
        if(recapture!=expected) {throw std::invalid_argument("yaw generation mismatch");}
        for(int axis=0;axis<6;++axis) {
          if(!leaves[axis] || (recapture && axis==3)) {leaves[axis]=std::make_unique<f::FixedLeaf>(axis,time,value[axis],error[axis]);}
          else {leaves[axis]->append(time,value[axis],error[axis]);}
        }last_visible=time;
      }else if(recapture) {throw std::invalid_argument("recapture without observation");}
      const double source_s=elapsed(source);std::cout<<"{\"kind\":\"frame\",\"id\":"<<frame<<",\"available\":"<<available<<",\"recapture\":"<<recapture<<",\"source_s\":"<<source_s<<",\"axes\":[";
      if(available) {for(int axis=0;axis<6;++axis) {
          if(axis) {std::cout<<',';}const auto & leaf=*leaves[axis];const auto & spec=leaf.spec();const auto & delta=leaf.last_delta();const bool fresh=leaf.samples()==1;
          std::cout<<"{\"axis\":"<<axis<<",\"samples\":"<<leaf.samples()<<",\"initial_rows\":"<<leaf.initial_rows()<<",\"spec\":";
          if(!fresh) {std::cout<<"null";}else {
            std::cout<<"{\"first\":"<<spec.first<<",\"reference\":"<<spec.reference<<",\"offset\":"<<spec.offset<<",\"amplitude\":"<<spec.amplitude<<",\"frequency\":"<<spec.frequency<<",\"radius\":"<<spec.radius<<",\"product_factor\":"<<spec.product_factor<<",\"scale\":";array(spec.scale);std::cout<<",\"prior_a\":";
            const auto & p=leaf.problem();array(std::vector<double>(p.a.begin(),p.a.begin()+leaf.initial_rows()*p.columns));std::cout<<",\"prior_b\":";array(std::vector<double>(p.b.begin(),p.b.begin()+leaf.initial_rows()));std::cout<<'}';
          }
          std::cout<<",\"q\":";array(delta.q);std::cout<<",\"positive\":"<<delta.positive<<",\"negative\":"<<delta.negative<<'}';
      }}std::cout<<"]}\n";
      if(tick==100 || tick==300 || tick==400 || tick==600) {
        for(int axis=0;axis<6;++axis) {auto & leaf=*leaves[axis];if(leaf.samples()<20) {throw std::runtime_error("unready prefix");}
          for(int derivative=0;derivative<3;++derivative) {for(double tau:{.05,.25,1.}) {
              const auto direction=leaf.direction(time,tau,derivative);
              for(int sign:{-1,1}) {
                auto q=direction.q;for(double & v:q) {v*=sign;}const auto begin=Clock::now();const auto r=leaf.support(q);const double whole=elapsed(begin);
                std::cout<<"{\"kind\":\"query\",\"frame\":"<<frame<<",\"axis\":"<<axis<<",\"derivative\":"<<derivative<<",\"tau\":"<<tau<<",\"sign\":"<<sign<<",\"q\":";array(q);std::cout<<",\"pad\":"<<direction.pad<<',';result(r);std::cout<<",\"whole_call_s\":"<<whole<<"}\n";
              }
          }}
        }
      }
      std::cout.flush();const double whole=elapsed(start);std::cout<<"{\"kind\":\"frame_clock\",\"frame\":"<<frame<<",\"parse_append_queries_serialize_flush_s\":"<<whole<<"}\n"<<std::flush;
    }
    std::string extra;if(std::cin>>extra) {throw std::invalid_argument("trailing input");}
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}return 0;
}
