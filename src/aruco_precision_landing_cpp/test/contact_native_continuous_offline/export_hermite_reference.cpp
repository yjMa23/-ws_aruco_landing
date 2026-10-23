// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_continuous.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
namespace nc=aruco_precision_landing_cpp::native_continuous_offline;
void interval(nc::Interval v) {std::cout<<'['<<v.lo<<','<<v.hi<<']';}
int main()
{
  try {
    std::cout<<std::setprecision(17);int id,count=0;
    while(std::cin>>id) {
      if(id!=count) {throw std::invalid_argument("reference input order");}
      nc::HermiteReference::Centers centers;
      for(auto & row:centers) {for(double & v:row) {if(!(std::cin>>v)) {throw std::invalid_argument("truncated reference");}}}
      const auto begin=std::chrono::steady_clock::now();const nc::HermiteReference reference(centers);
      const auto caps=reference.derivative_caps456();
      std::cout<<"{\"id\":"<<id<<",\"caps456\":["<<caps[0]<<','<<caps[1]<<','<<caps[2]<<"],\"rate\":"<<reference.value(1,{0.,1.}).magnitude()<<",\"cells\":[";
      for(int k=0;k<200;++k) {
        if(k) {std::cout<<',';}const double left=static_cast<double>(k)/200.,right=static_cast<double>(k+1)/200.;
        std::cout<<"{\"left\":"<<left<<",\"right\":"<<right<<",\"range\":[";
        for(int d=0;d<3;++d) {if(d) {std::cout<<',';}interval(reference.value(d,{left,right}));}std::cout<<"]}";
      }
      std::cout<<"],\"points\":[";
      for(int k=0;k<=400;++k) {
        if(k) {std::cout<<',';}const double tau=static_cast<double>(k)/400.;std::cout<<'[';
        for(int d=0;d<3;++d) {if(d) {std::cout<<',';}interval(reference.value(d,nc::Interval(tau)));}std::cout<<']';
      }
      std::cout<<"]}\n"<<std::flush;
      const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
      std::cout<<"{\"clock_id\":"<<id<<",\"construct_caps_200cells_401points_json_flush_s\":"<<elapsed<<"}\n"<<std::flush;++count;
    }
    if(!std::cin.eof() || count!=120) {throw std::invalid_argument("expected120 original curves");}
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
