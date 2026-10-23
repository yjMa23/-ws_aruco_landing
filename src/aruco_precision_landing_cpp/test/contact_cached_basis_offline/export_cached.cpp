// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cached_basis.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
namespace a=aruco_precision_landing_cpp::cached_basis_offline;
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
      const auto prepared=Clock::now();const a::Cache cache(p,seed);const double prepare_s=seconds(prepared);
      std::cout<<"{\"kind\":\"prepare\",\"matrix\":"<<id<<",\"bases\":"<<cache.bases()<<",\"prepare_s\":"<<prepare_s<<"}\n";
      for(int j=0;j<queries;++j) {
        int local;std::vector<double> q(columns);
        if(!(std::cin>>local) || local!=j) {throw std::invalid_argument("invalid query id");}
        for(double & x:q) {if(!(std::cin>>x)) {throw std::invalid_argument("invalid query value");}}
        const auto start=Clock::now();const auto result=cache.support(q);const double query_s=seconds(start);
        const bool compare=(j/2)%10==0;
        const auto refstart=Clock::now();n::Result ref;
        if(compare) {ref=n::solve(p,q,false);}
        const double reference_s=compare?seconds(refstart):0.;
        std::cout<<"{\"kind\":\"query\",\"id\":"<<id*402+j<<",\"matrix\":"<<id<<",\"local\":"<<local<<",\"bound\":";number(result.bound);
        std::cout<<",\"rows\":[";for(int i=0;i<result.size;++i) {if(i) {std::cout<<',';}std::cout<<result.rows[i];}
        std::cout<<"],\"weights\":[";for(int i=0;i<result.size;++i) {if(i) {std::cout<<',';}number(result.weights[i]);}
        std::cout<<"],\"query_s\":"<<query_s<<",\"reference_s\":"<<reference_s<<",\"reference\":";
        if(!compare) {std::cout<<"null}\n";continue;}
        std::cout<<"{\"status\":"<<ref.status<<",\"valid\":"<<(ref.valid?"true":"false")<<",\"iterations\":"<<ref.iterations<<",\"bound\":";number(ref.certified_bound);
        std::cout<<",\"primal\":";array(ref.primal);std::cout<<",\"dual\":";array(ref.dual);
        std::cout<<",\"prepare_s\":"<<ref.prepare_s<<",\"solve_s\":"<<ref.solve_s<<",\"certify_s\":"<<ref.certify_s<<",\"total_s\":"<<ref.total_s<<"}}\n";
      }
      std::cout.flush();
    }
    std::string extra;if(std::cin>>extra) {throw std::invalid_argument("trailing input");}
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
  return 0;
}
