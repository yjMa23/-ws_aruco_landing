// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "query_slot.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
namespace s=aruco_precision_landing_cpp::query_slot_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
using Clock=std::chrono::steady_clock;
double seconds(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
void number(double x) {if(std::isfinite(x)) {std::cout<<x;}else {std::cout<<"null";}}
void array(const std::vector<double> & x) {std::cout<<'[';for(std::size_t i=0;i<x.size();++i) {if(i) {std::cout<<',';}number(x[i]);}std::cout<<']';}
int main()
{
  try {
    std::cout<<std::setprecision(17);int count;if(!(std::cin>>count) || count!=40) {throw std::invalid_argument("matrix count");}
    for(int k=0;k<count;++k) {
      int id,columns,m,seeds,queries;
      if(!(std::cin>>id>>columns>>m>>seeds>>queries) || id!=k || columns<1 || columns>7 || m<0 || m>2048 || seeds!=6 || queries!=402) {throw std::invalid_argument("matrix header");}
      n::Problem p;p.columns=columns;p.a.resize(m*columns);p.b.resize(m);
      for(auto * v:{&p.a,&p.b}) {for(double & x:*v) {if(!(std::cin>>x)) {throw std::invalid_argument("matrix value");}}}
      double ignored;for(int i=0;i<seeds*m;++i) {if(!(std::cin>>ignored)) {throw std::invalid_argument("seed value");}}
      const auto prep=Clock::now();s::Support solver(p);const double prepare_s=seconds(prep);
      std::cout<<"{\"kind\":\"prepare\",\"matrix\":"<<id<<",\"one_session_prepare_s\":"<<prepare_s<<",\"input_seed_count_not_consumed\":6}\n";
      for(int j=0;j<queries;++j) {
        int local;std::vector<double> q(columns);if(!(std::cin>>local) || local!=j) {throw std::invalid_argument("query id");}
        for(double & x:q) {if(!(std::cin>>x)) {throw std::invalid_argument("query value");}}
        const auto start=Clock::now();const auto result=solver.support(j%18,q);const double whole=seconds(start);const auto & b=result.certificate;const auto & f=result.fallback;
        std::cout<<"{\"kind\":\"query\",\"id\":"<<k*402+j<<",\"matrix\":"<<k<<",\"local\":"<<j<<",\"slot\":"<<j%18<<",\"valid\":true,\"cached\":"<<(result.cached?"true":"false")<<",\"used_fallback\":"<<(result.used_fallback?"true":"false")<<",\"bound\":";number(result.upper);
        std::cout<<",\"sparse_bound\":";number(b.bound);std::cout<<",\"rows\":[";for(int i=0;i<b.size;++i) {if(i) {std::cout<<',';}std::cout<<b.rows[i];}std::cout<<"],\"weights\":[";for(int i=0;i<b.size;++i) {if(i) {std::cout<<',';}number(b.weights[i]);}std::cout<<']';
        std::cout<<",\"backend_basis_prepared\":"<<(result.backend_basis_prepared?"true":"false");
        std::cout<<",\"new_rows_checked\":"<<result.new_rows_checked<<",\"backend_attempted\":"<<(f.backend_attempted?"true":"false")<<",\"used_backend\":"<<(f.used_backend?"true":"false")<<",\"backend\":";
        if(!f.backend_attempted) {std::cout<<"null";}else {
          const auto & b=f.backend;std::cout<<"{\"valid\":"<<(b.valid?"true":"false")<<",\"status\":"<<b.status<<",\"iterations\":"<<b.iterations<<",\"bound\":";number(b.certified_bound);std::cout<<",\"primal\":";array(b.primal);std::cout<<",\"dual\":";array(b.dual);std::cout<<",\"prepare_s\":"<<b.prepare_s<<",\"solve_s\":"<<b.solve_s<<",\"certify_s\":"<<b.certify_s<<",\"total_s\":"<<b.total_s<<'}';
        }
        std::cout<<",\"fallback\":";
        if(!result.used_fallback) {std::cout<<"null";}else {
          std::cout<<"{\"stop\":"<<static_cast<int>(f.stop)<<",\"pivots\":"<<f.pivots<<",\"initial\":"<<f.initial<<",\"primal\":";array(f.primal);std::cout<<",\"max_violation\":";number(f.max_violation);std::cout<<",\"cache_s\":"<<f.cache_s<<",\"basis_s\":"<<f.basis_s<<",\"scan_s\":"<<f.scan_s<<",\"pivot_s\":"<<f.pivot_s<<",\"certify_s\":"<<f.certify_s<<",\"backend_whole_s\":"<<f.backend_whole_s<<",\"total_s\":"<<f.total_s<<'}';
        }
        std::cout<<",\"check_s\":"<<result.check_s<<",\"certify_s\":"<<result.certify_s<<",\"retighten_s\":"<<result.retighten_s<<",\"total_s\":"<<result.total_s<<",\"whole_call_s\":"<<whole<<"}\n";
      }std::cout.flush();
      const double batch=seconds(prep);std::cout<<"{\"kind\":\"batch\",\"matrix\":"<<id<<",\"prepare_queries_json_flush_s\":"<<batch<<"}\n"<<std::flush;
    }
    std::string extra;if(std::cin>>extra) {throw std::invalid_argument("trailing input");}
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
