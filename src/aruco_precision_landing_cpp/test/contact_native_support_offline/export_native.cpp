// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_support.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace a = aruco_precision_landing_cpp::native_support_offline;
void number(double x) {if(std::isfinite(x)) {std::cout<<x;} else {std::cout<<"null";}}
void array(const std::vector<double> & x)
{std::cout<<'[';for(std::size_t i=0;i<x.size();++i) {if(i) {std::cout<<',';}number(x[i]);}std::cout<<']';}
int main()
{
  try {
    std::cout<<std::setprecision(17);int count;if(!(std::cin>>count) || count<0 || count>10000) {throw std::invalid_argument("invalid fixture count");}
    for(int k=0;k<count;++k) {
      int id,n,m,phase;if(!(std::cin>>id>>n>>m>>phase) || id!=k || n<1 || n>7 || m<0 || m>2048 || (phase!=0 && phase!=1)) {throw std::invalid_argument("invalid fixture header");}
      a::Problem p;p.columns=n;p.a.resize(n*m);p.b.resize(m);std::vector<double> q(phase?0:n);
      for(auto * values:{&p.a,&p.b,&q}) {for(double & x:*values) {if(!(std::cin>>x)) {throw std::invalid_argument("invalid fixture value");}}}
      const auto r=a::solve(p,q,phase);std::cout<<"{\"id\":"<<id<<",\"phase\":"<<(phase?"true":"false")<<",\"valid\":"<<(r.valid?"true":"false")<<",\"status\":"<<r.status<<",\"iterations\":"<<r.iterations<<",\"bound\":";number(r.certified_bound);std::cout<<",\"primal\":";array(r.primal);std::cout<<",\"dual\":";array(r.dual);std::cout<<",\"prepare_s\":"<<r.prepare_s<<",\"solve_s\":"<<r.solve_s<<",\"certify_s\":"<<r.certify_s<<",\"total_s\":"<<r.total_s<<"}\n";std::cout.flush();
    }
    std::string extra;if(std::cin>>extra) {throw std::invalid_argument("trailing fixture tokens");}
  } catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
  return 0;
}
