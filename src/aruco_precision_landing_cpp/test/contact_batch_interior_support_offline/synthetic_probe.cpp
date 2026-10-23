// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include <nlohmann/json.hpp>
#include <iostream>

namespace b=aruco_precision_landing_cpp::batch_interior_support_offline;
using J=nlohmann::json;
J interval(b::Interval value) {return J::array({value.lo,value.hi});}
J intervals(const std::vector<b::Interval> & values)
{J out=J::array();for(auto value:values) {out.push_back(interval(value));}return out;}
b::Problem box(int n)
{
  b::Problem p;p.columns=n;for(int j=0;j<n;++j) {for(int sign:{1,-1}) {
    for(int k=0;k<n;++k) {p.a.push_back(k==j?sign:0.);}p.b.push_back(.5);
  }}return p;
}
/**
 * @brief 只构造八个固定解析例并输出原模型、乘子与外界，供独立读者核验。
 * @param argc 必须1，不接收文件或外部矩阵；argv不使用。
 * @return 0实际完整输出；2参数非法；3输出流失败。
 * @throws std::exception 分配/同步异常向调用方传播，不产生控制副作用。
 */
int main(int argc,char **)
{
  if(argc!=1) {return 2;}
  for(int id=0;id<8;++id) {
    auto p=box(id==1?7:2);std::vector<std::vector<double>> qs;
    if(id<=1) {for(int j=0;j<p.columns;++j) {for(int sign:{1,-1}) {std::vector<double> q(p.columns);q[j]=sign;qs.push_back(q);}}}
    if(id==2 || id==3) {p.b[1]=-.1;}
    if(id==2) {qs={{1.,1.},{-1.,0.}};}
    if(id==4 || id==6) {p.b[1]=-.75;}
    if(id==5) {
      for(int r=0;r<4;++r) {const double scale=r%2?1e-6:1e6;p.b[r]*=scale;for(int j=0;j<2;++j) {p.a[2*r+j]*=scale;}}
      qs={{1.,-1.}};
    }
    if(id==6) {qs={{0.,0.}};}if(id==7) {p.b[0]=p.b[1]=0.;}
    b::Batch engine;const auto deadline=b::Clock::now()+std::chrono::seconds(10);engine.synchronize(p,1,"synthetic",deadline);
    auto r=engine.solve(qs,true,1,deadline);J supports=J::array();
    for(const auto & s:r.supports) {supports.push_back({{"valid",s.valid},{"iterations",s.iterations},{"reason",s.reason},{"point",s.point},
      {"weights",s.weights},{"B",interval(s.rhs)},{"C",intervals(s.columns)},{"U",interval(s.upper)},{"L",interval(s.lower)}});}
    const auto & ph=r.phase;
    J phase={{"state",ph.state},{"iterations",ph.iterations},{"support_index",ph.support_index},{"solved",ph.solved},{"method",ph.method},
      {"point",ph.point},{"weights",ph.weights},{"B",interval(ph.rhs)},{"C",intervals(ph.columns)},
      {"S_I",interval(ph.physical_sum)},{"D",interval(ph.lower)}};
    std::cout<<J({{"id",id},{"revision",1},{"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},{"queries",qs},
      {"valid",r.valid},{"reason",r.reason},{"supports",supports},{"phase",phase},{"elapsed_s",r.elapsed_s},
      {"actual_physical_input_read",false},{"source_gate_pass",false},{"full_offline_goal_pass",false}}).dump()<<'\n';
  }
  std::cout<<J({{"record","synthetic_summary"},{"requests",8},{"supports",22},{"actual_physical_input_read",false},
    {"source_gate_pass",false},{"full_offline_goal_pass",false}}).dump()<<'\n';std::cout.flush();return std::cout.good()?0:3;
}
