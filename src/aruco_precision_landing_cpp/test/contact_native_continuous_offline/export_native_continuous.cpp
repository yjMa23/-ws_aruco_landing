// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_continuous.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point t) {return std::chrono::duration<double>(Clock::now()-t).count();}
int main()
{
  namespace nc=aruco_precision_landing_cpp::native_continuous_offline;
  try {
    std::cout<<std::setprecision(17);int count=0,id;
    while(true) {
      const auto start=Clock::now();if(!(std::cin>>id)) {if(std::cin.eof()) {break;}throw std::runtime_error("invalid id");}
      if(id!=count) {throw std::runtime_error("nonconsecutive id");}nc::Input input;
      for(auto & axis:input.anchor) {for(auto & order:axis) {for(auto & v:order) {
            double lo,hi;if(!(std::cin>>lo>>hi)) {throw std::runtime_error("truncated anchor");}v=nc::Interval(lo,hi);
          }}}
      for(auto & axis:input.derivative_cap) {for(auto & v:axis) {if(!(std::cin>>v)) {throw std::runtime_error("truncated cap");}}}
      if(!(std::cin>>input.roll_rate_max>>input.pitch_rate_max)) {throw std::runtime_error("truncated rate");}
      const double parse_s=elapsed(start);const auto construction=Clock::now();const nc::Envelope model;
      const double construction_s=elapsed(construction);const auto cold=Clock::now();const auto a=model.predict(input);
      const double cold_predict_s=elapsed(cold);const auto hot=Clock::now();const auto cells=model.predict(input);
      const double hot_predict_s=elapsed(hot);
      std::cout<<"{\"id\":"<<id<<",\"cells\":[";
      for(int k=0;k<200;++k) {
        const auto & c=cells[k];if(k) {std::cout<<',';}
        std::cout<<"{\"left\":"<<c.left<<",\"right\":"<<c.right<<",\"error\":[";
        for(int axis=0;axis<6;++axis) {if(axis) {std::cout<<',';}std::cout<<'[';
          for(int j=0;j<3;++j) {const auto v=c.error[axis][j];
            if(v.lo!=a[k].error[axis][j].lo || v.hi!=a[k].error[axis][j].hi) {throw std::runtime_error("cold hot mismatch");}
            if(j) {std::cout<<',';}std::cout<<'['<<v.lo<<','<<v.hi<<']';
          }std::cout<<']';
        }
        std::cout<<"],\"balls\":[";for(int j=0;j<4;++j) {if(j) {std::cout<<',';}std::cout<<c.balls[j];}std::cout<<"]}";
      }
      std::cout<<"]}\n"<<std::flush;const double whole_s=elapsed(start);
      std::cout<<"{\"clock_id\":"<<id<<",\"parse_s\":"<<parse_s<<",\"construction_s\":"<<construction_s<<
        ",\"cold_predict_s\":"<<cold_predict_s<<",\"hot_predict_s\":"<<hot_predict_s<<
        ",\"parse_construct_two_predict_serialize_flush_s\":"<<whole_s<<"}\n"<<std::flush;++count;
    }
    if(count!=20) {throw std::runtime_error("expected frozen20");}
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}return 0;
}
