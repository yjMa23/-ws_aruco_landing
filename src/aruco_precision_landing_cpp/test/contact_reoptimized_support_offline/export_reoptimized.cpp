// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "reoptimized_support.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
namespace a=aruco_precision_landing_cpp::reoptimized_support_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
using Clock=std::chrono::steady_clock;
double seconds(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
void number(double x) {if(std::isfinite(x)) {std::cout<<x;}else {std::cout<<"null";}}
void array(const std::vector<double> & x)
{std::cout<<'[';for(std::size_t i=0;i<x.size();++i) {if(i) {std::cout<<',';}number(x[i]);}std::cout<<']';}
int main()
{
  try {
    std::cout<<std::setprecision(17);int count;
    if(!(std::cin>>count) || count!=40) {throw std::invalid_argument("invalid matrix count");}
    for(int k=0;k<count;++k) {
      int id,columns,m,seeds,queries;
      if(!(std::cin>>id>>columns>>m>>seeds>>queries) || id!=k || columns<1 || columns>7 ||
        m<0 || m>2048 || seeds!=6 || queries!=402) {throw std::invalid_argument("invalid matrix header");}
      n::Problem p;p.columns=columns;p.a.resize(m*columns);p.b.resize(m);
      std::vector<std::vector<double>> seed(seeds,std::vector<double>(m));
      for(auto * v:{&p.a,&p.b}) {for(double & x:*v) {if(!(std::cin>>x)) {throw std::invalid_argument("invalid problem value");}}}
      for(auto & v:seed) {for(double & x:v) {if(!(std::cin>>x)) {throw std::invalid_argument("invalid seed value");}}}
      const auto prepared=Clock::now();a::Session lower(p,seed),upper(p,seed);const double prepare_s=seconds(prepared);
      std::cout<<"{\"kind\":\"prepare\",\"matrix\":"<<id<<",\"two_sessions_prepare_s\":"<<prepare_s<<"}\n";
      for(int j=0;j<queries;++j) {
        int local;std::vector<double> q(columns);
        if(!(std::cin>>local) || local!=j) {throw std::invalid_argument("invalid query id");}
        for(double & x:q) {if(!(std::cin>>x)) {throw std::invalid_argument("invalid query value");}}
        const auto start=Clock::now();const auto result=(j%2?upper:lower).support(q);const double whole_s=seconds(start);const auto & bound=result.certificate;
        std::cout<<"{\"kind\":\"query\",\"id\":"<<id*402+j<<",\"matrix\":"<<id<<",\"local\":"<<local<<",\"valid\":true,\"bound\":";number(result.final_bound);
        std::cout<<",\"sparse_bound\":";number(bound.bound);
        std::cout<<",\"rows\":[";for(int i=0;i<bound.size;++i) {if(i) {std::cout<<',';}std::cout<<bound.rows[i];}
        std::cout<<"],\"weights\":[";for(int i=0;i<bound.size;++i) {if(i) {std::cout<<',';}number(bound.weights[i]);}
        std::cout<<"],\"stop\":"<<static_cast<int>(result.stop)<<",\"pivots\":"<<result.pivots<<",\"initial\":"<<result.initial<<",\"clipped\":"<<result.clipped<<",\"primal\":";array(result.primal);
        std::cout<<",\"max_violation\":";number(result.max_violation);
        std::cout<<",\"backend_attempted\":"<<(result.backend_attempted?"true":"false")<<",\"used_backend\":"<<(result.used_backend?"true":"false")<<",\"backend_whole_s\":"<<result.backend_whole_s<<",\"backend\":";
        if(!result.backend_attempted) {std::cout<<"null";}else {
          const auto & backend=result.backend;
          std::cout<<"{\"valid\":"<<(backend.valid?"true":"false")<<",\"status\":"<<backend.status<<",\"iterations\":"<<backend.iterations<<",\"bound\":";number(backend.certified_bound);
          std::cout<<",\"primal\":";array(backend.primal);std::cout<<",\"dual\":";array(backend.dual);
          std::cout<<",\"prepare_s\":"<<backend.prepare_s<<",\"solve_s\":"<<backend.solve_s<<",\"certify_s\":"<<backend.certify_s<<",\"total_s\":"<<backend.total_s<<'}';
        }
        std::cout<<",\"cache_s\":"<<result.cache_s<<",\"basis_s\":"<<result.basis_s<<",\"scan_s\":"<<result.scan_s<<",\"pivot_s\":"<<result.pivot_s<<",\"certify_s\":"<<result.certify_s<<",\"total_s\":"<<result.total_s<<",\"whole_call_s\":"<<whole_s<<"}\n";
      }
      std::cout.flush();
    }
    std::string extra;if(std::cin>>extra) {throw std::invalid_argument("trailing input");}
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
  return 0;
}
