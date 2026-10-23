// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "strip_ellipsoid.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>

namespace s=aruco_precision_landing_cpp::strip_ellipsoid_offline;
namespace
{
using Clock=std::chrono::steady_clock;
void vector(std::ostream & out,const s::Vector & v) {for (double x:v) {out << ',' << x;}}
void matrix(std::ostream & out,const s::Matrix & q)
{for (int i=0;i<6;++i) {for (int j=i;j<6;++j) {out << ',' << q(i,j);}}}
}
/** @brief 导出固定数学夹具的全数值/耗时；不读观测/GT，不运行控制或plant。 */
int main(int argc,char ** argv)
{
  try {
    if (argc!=2 || !std::filesystem::create_directory(argv[1])) {throw std::runtime_error("new output directory required");}
    std::ofstream out(std::filesystem::path(argv[1])/"updates.csv"),timing(std::filesystem::path(argv[1])/"timing.csv");
    out.exceptions(std::ios::badbit|std::ios::failbit);timing.exceptions(std::ios::badbit|std::ios::failbit);
    out << std::setprecision(17);timing << std::setprecision(17);
    out << "id,sequence,status";for (int j=0;j<74;++j) {out << ",v" << j;}out << '\n';
    timing << "id,update_s,support_s,through_numeric_flush_s\n";
    std::mt19937 generator(20261018);std::uniform_real_distribution<double> uniform(-1.,1.);
    auto random=[&]() {s::Vector v;for (double & x:v) {x=uniform(generator);}return v;};
    int id=0;int counts[5]={};
    auto emit=[&](int sequence,const s::State & old,const s::Vector & a,double y,double epsilon) {
        const auto begin=Clock::now();const auto result=s::update(old,a,y,epsilon);const auto support_start=Clock::now();
        const auto direction=random();const auto bound=s::support(result.state,direction);const auto support_end=Clock::now();
        if (!bound) {throw std::runtime_error("fixture support failed");}
        out << id << ',' << sequence << ',' << int(result.status);vector(out,old.center);matrix(out,old.shape);vector(out,a);
        out << ',' << y << ',' << epsilon << ',' << result.beta << ',' << result.k_lower << ',' << result.k_upper << ',' << result.center_error_square;
        vector(out,result.state.center);matrix(out,result.state.shape);vector(out,direction);out << ',' << bound->lower << ',' << bound->upper << '\n';out.flush();
        const auto end=Clock::now();timing << id << ',' << std::chrono::duration<double>(support_start-begin).count()
          << ',' << std::chrono::duration<double>(support_end-support_start).count() << ',' << std::chrono::duration<double>(end-begin).count() << '\n';timing.flush();
        ++id;++counts[int(result.status)];return result;
      };
    for (int k=0;k<64;++k) {
      const auto center=random();auto old=*s::from_box(center,s::Vector::Ones());s::Matrix t=s::Matrix::Identity();t(1,0)=.25;t(3,2)=-.125;old.shape=t*old.shape*t.transpose();
      auto a=random();double y=a.dot(old.center)+uniform(generator),epsilon=.1;
      if (k==0) {a.setZero();y=.2;}if (k==1) {a.setZero();y=.05;}
      if (k==2) {a=s::Vector::Unit(0);y=10.;}if (k==3) {epsilon=20.;}
      if (k==4) {a=s::Vector::Unit(0);y=old.center[0];epsilon=1e-160;}
      emit(-1,old,a,y,epsilon);
    }
    for (int sequence=0;sequence<8;++sequence) {
      auto state=*s::from_box(s::Vector::Zero(),s::Vector::Ones());const s::Vector point=.2*random();
      for (int step=0;step<64;++step) {
        const auto a=random();const double epsilon=.03,y=a.dot(point)+.5*epsilon*uniform(generator);
        const auto result=emit(sequence,state,a,y,epsilon);
        if (result.status==s::Status::kEmpty || result.status==s::Status::kInvalid) {throw std::runtime_error("consistent fixture rejected");}
        state=result.state;
      }
    }
    std::cout << "records=" << id << "; statuses=";
    for (int n:counts) {std::cout << n << ',';}std::cout << "; H=0\n";return id==576?0:1;
  } catch (const std::exception & error) {std::cerr << error.what() << '\n';return 1;}
}
