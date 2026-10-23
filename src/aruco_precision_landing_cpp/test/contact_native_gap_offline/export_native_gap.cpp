// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_gap.hpp"
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
namespace a=aruco_precision_landing_cpp::native_gap_offline;
namespace c=aruco_precision_landing_cpp;
void number(double x) {if(std::isfinite(x)) {std::cout<<x;}else {std::cout<<"null";}}
template<class T> void array(const T & x)
{std::cout<<'[';bool first=true;for(double v:x) {if(!first) {std::cout<<',';}first=false;number(v);}std::cout<<']';}
int main()
{
 try {
  std::cout<<std::setprecision(17);int count;if(!(std::cin>>count) || count!=8060) {throw std::invalid_argument("invalid fixture count");}
  for(int k=0;k<count;++k) {
   int id;if(!(std::cin>>id) || id!=k) {throw std::invalid_argument("invalid fixture id");}
   double v[66];for(double & x:v) {if(!(std::cin>>x) || !std::isfinite(x)) {throw std::invalid_argument("invalid fixture value");}}
   c::ContactUncertaintyInput i;i.parameters=c::TerminalNominalModel::synthetic_development_parameters();a::Native native;int j=0;
   const auto vector=[&]() {Eigen::Vector3d value;for(int axis=0;axis<3;++axis) {value[axis]=v[j++];}return value;};
   const auto quaternion=[&]() {const int index=j;j+=4;return Eigen::Quaterniond(v[index],v[index+1],v[index+2],v[index+3]);};
   i.state.position_com_ned_m=vector();i.state.velocity_com_ned_mps=vector();i.state.orientation_body_frd_to_ned=quaternion();i.control.collective_thrust_n=v[j++];i.control.body_rate_sp_frd_radps=vector();i.previous_control.collective_thrust_n=v[j++];i.previous_control.body_rate_sp_frd_radps=vector();i.deck.position_ned_m=vector();i.deck.velocity_ned_mps=vector();i.deck.orientation_deck_up_to_ned=quaternion();i.deck.angular_velocity_deck_radps=vector();
   const auto bounds=[&]() {const int index=j;j+=4;return c::ContactRigidBodyErrorBounds{v[index],v[index+1],v[index+2],v[index+3]};};
   const auto motion=[&]() {const int index=j;j+=4;return c::ContactMotionEnvelope{v[index],v[index+1],v[index+2],v[index+3]};};
   i.uav=bounds();i.deck_error=bounds();i.uav_motion=motion();i.deck_motion=motion();i.thrust_error_n=v[j++];i.previous_thrust_error_n=v[j++];i.previous_rate_error_radps=v[j++];i.time_error_s=v[j++];native.angles=vector();for(auto & e:native.error) {e[0]=v[j++];e[1]=v[j++];}if(j!=66) {throw std::runtime_error("fixture parse mismatch");}
   const auto start=std::chrono::steady_clock::now();const auto result=a::evaluate(i,native);const double whole=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
   Eigen::Matrix<double,39,1> nominal_path;Eigen::Matrix<double,42,1> nominal_terminal;c::TerminalNominalModel::path_margins(i.state,i.previous_control,i.control,i.deck,i.parameters,&nominal_path);c::TerminalNominalModel::terminal_margins(i.state,i.control,i.deck,i.parameters,&nominal_terminal);
   std::cout<<"{\"id\":"<<id<<",\"status\":"<<static_cast<int>(result.status)<<",\"valid\":"<<(result.margins.valid?"true":"false")<<",\"feasible\":"<<(result.margins.feasible?"true":"false")<<",\"resolved\":"<<(result.margins.numerically_resolved?"true":"false")<<",\"base_valid\":"<<(result.base.valid?"true":"false")<<",\"base_feasible\":"<<(result.base.feasible?"true":"false")<<",\"gap\":[";
   for(int foot=0;foot<4;++foot) {if(foot) {std::cout<<',';}array(result.gap[foot]);}
   std::cout<<"],\"path\":";array(result.margins.path_lower);std::cout<<",\"terminal\":";array(result.margins.terminal_lower);std::cout<<",\"base_path\":";array(result.base.path_lower);std::cout<<",\"base_terminal\":";array(result.base.terminal_lower);std::cout<<",\"nominal_path\":";array(nominal_path);std::cout<<",\"nominal_terminal\":";array(nominal_terminal);std::cout<<",\"total_s\":"<<result.total_s<<",\"whole_call_s\":"<<whole<<"}\n";
  }
  std::string extra;if(std::cin>>extra) {throw std::invalid_argument("trailing fixture data");}
 }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
 return 0;
}
