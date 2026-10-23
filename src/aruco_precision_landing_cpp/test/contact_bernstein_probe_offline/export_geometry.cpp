// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "native_continuous.hpp"
#include "current_state_taylor.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cfenv>
#include <iostream>
#include <stdexcept>
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
namespace j=aruco_precision_landing_cpp::joint_strip_offline;
using I=j::Interval;
using Json=nlohmann::json;
namespace
{
// 原continuous_snapshot私有公式原样用于离线诊断，避免改变已冻结生产者的接口/计算。
double ideal_gap(const std::array<I,3> & angle,const n::Cell & cell)
{
  const auto y=j::sine_cosine(angle[0]),r=j::sine_cosine(angle[1]),p=j::sine_cosine(angle[2]);
  const std::array<I,3> normal{y[1]*p[0]+y[0]*r[0]*p[1],-y[0]*p[0]+y[1]*r[0]*p[1],-r[1]*p[1]};
  std::array<I,6> delta,eta;for(int k=0;k<6;++k) {delta[k]=cell.error[k][0]+I(-2e-10,2e-10);eta[k]=I(delta[k].magnitude());}
  const I rotation=eta[3]+eta[4]+eta[5],position=j::root(j::square(eta[0])+j::square(eta[1])+j::square(eta[2]));double maximum=0.;
  for(double x:{-.125,.125}) {for(double z:{-.132,.132}) {
      const std::array<I,3> angular{I(x)*r[0]+I(z)*p[0]*r[1],-I(z)*p[1],I(x)};I linear;
      for(int k=0;k<3;++k) {linear=linear-normal[k]*delta[k]+angular[k]*delta[k+3];}
      const I arm=j::root(j::square(I(x))+j::square(I(z))+j::square(I(.005)));
      const I budget=I(linear.magnitude())+arm*j::square(rotation)/I(2.)+rotation*position+I(2e-10);maximum=std::max(maximum,budget.hi);
  }}return maximum;
}
bool inside_task(double origin,double right)
{
  const double sum=origin+right,z=sum-origin,error=(origin-(sum-z))+(right-z);
  return sum<1030. || (sum==1030. && error<=0.);
}
}
/**
 * @brief 对同一二次参考及完整200cell误差执行原四球/脚点公式；不运行controller/plant。
 * @return 合法完整输入为0；shape/clock/有限性/舍入/IO错误退出1并保留原始前缀。
 */
int main()
{
  try {
    if(std::fegetround()!=FE_TONEAREST) {throw std::runtime_error("nearest rounding required");}
    std::string line;while(std::getline(std::cin,line)) {
      const auto started=std::chrono::steady_clock::now();const Json input=Json::parse(line);
      const double origin=input.at("origin");const auto & axes=input.at("axes");const auto & errors=input.at("errors");
      const auto rates=input.at("rate").get<std::array<double,2>>();
      if(!std::isfinite(origin) || axes.size()!=6 || errors.size()!=200) {throw std::invalid_argument("complete six-axis200-cell input required");}
      std::array<double,6> reference{};std::array<std::array<double,3>,6> mean{};
      for(int axis=0;axis<6;++axis) {
        if(axes[axis].at("kind")!="current_state_taylor") {throw std::invalid_argument("same quadratic reference required");}
        reference[axis]=axes[axis].at("reference");mean[axis]=axes[axis].at("mean_pva").get<std::array<double,3>>();
        if(!std::isfinite(reference[axis]) || reference[axis]>origin || origin-reference[axis]>1.) {throw std::invalid_argument("reference clock outside source age");}
      }
      Json cells=Json::array();double best=1e300,longest=0.,run_start=0.;bool running=false;std::size_t inside=0;
      for(int k=0;k<200;++k) {
        n::Cell cell;cell.left=static_cast<double>(k)/200.;cell.right=static_cast<double>(k+1)/200.;
        if(errors[k].size()!=6) {throw std::invalid_argument("six error axes required");}
        for(int axis=0;axis<6;++axis) {
          if(errors[k][axis].size()!=3) {throw std::invalid_argument("three error derivatives required");}
          for(int d=0;d<3;++d) {
            if(errors[k][axis][d].size()!=2) {throw std::invalid_argument("error interval pair required");}
            cell.error[axis][d]=I(errors[k][axis][d][0].get<double>(),errors[k][axis][d][1].get<double>());
          }
        }
        n::state_error_balls(cell,rates[0],rates[1]);std::array<I,3> angle;
        for(int a=0;a<3;++a) {angle[a]=n::quadratic_reference(mean[a+3],0,I(origin)+I(cell.left,cell.right)-I(reference[a+3]))+I(-2e-10,2e-10);}
        const double gap=ideal_gap(angle,cell);const bool in_task=inside_task(origin,cell.right),good=in_task && gap<.005;
        if(in_task) {best=std::min(best,gap);}
        if(good) {++inside;if(!running) {run_start=cell.left;running=true;}longest=std::max(longest,(I(cell.right)-I(run_start)).lo);}else {running=false;}
        cells.push_back({{"start",cell.left},{"end",cell.right},{"axis_error",errors[k]},{"balls",cell.balls},{"ideal_gap_budget_m",gap},{"ideal_cell_sufficient",good},{"inside_original_task",in_task}});
      }
      const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
      std::cout<<Json{{"variant",input.at("variant")},{"origin",origin},{"curves",axes},{"rate",rates},{"cells",cells},{"ideal_inside_cells",inside},{"minimum_inside_ideal_gap_m",best},{"longest_ideal_run_s",longest},{"geometry_only_s",elapsed},{"H_s",0},{"not_actual_source_or_control_or_plant",true}}.dump()<<'\n';
      if(!std::cout) {throw std::runtime_error("geometry output failure");}
    }
    if(std::cin.bad()) {throw std::runtime_error("geometry input failure");}
    std::cout.flush();if(!std::cout) {throw std::runtime_error("geometry output failure");}
  }catch(const std::exception & error) {std::cerr<<error.what()<<'\n';return 1;}
}
