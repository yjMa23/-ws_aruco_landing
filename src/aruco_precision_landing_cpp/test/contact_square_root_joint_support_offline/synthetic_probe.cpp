// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <cmath>

namespace b=aruco_precision_landing_cpp::square_root_joint_support_offline;
using J=nlohmann::json;
J interval(b::Interval value) {return J::array({value.lo,value.hi});}
J intervals(const std::vector<b::Interval> & values)
{J out=J::array();for(auto value:values) {out.push_back(interval(value));}return out;}
J witness(const b::LowerWitness & w)
{return {{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",interval(w.value)}};}
b::Problem box(int n)
{
  b::Problem p;p.columns=n;for(int j=0;j<n;++j) {for(int sign:{1,-1}) {
    for(int k=0;k<n;++k) {p.a.push_back(k==j?sign:0.);}p.b.push_back(.5);
  }}return p;
}
/**
 * @brief 构造固定解析批例及六个可行下界例，输出原模型、乘子与外界，供独立读者核验。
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
      {"numeric_gate",s.numeric_gate},{"witness",witness(s.witness)},{"weights",s.weights},{"B",interval(s.rhs)},{"C",intervals(s.columns)},{"U",interval(s.upper)},{"L",interval(s.lower)}});}
    const auto & ph=r.phase;
    J phase={{"state",ph.state},{"iterations",ph.iterations},{"support_index",ph.support_index},{"solved",ph.solved},{"method",ph.method},
      {"point",ph.point},{"weights",ph.weights},{"B",interval(ph.rhs)},{"C",intervals(ph.columns)},
      {"S_I",interval(ph.physical_sum)},{"D",interval(ph.lower)}};
    std::cout<<J({{"id",id},{"revision",1},{"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},{"queries",qs},
      {"valid",r.valid},{"reason",r.reason},{"supports",supports},{"phase",phase},{"elapsed_s",r.elapsed_s},
      {"actual_physical_input_read",false},{"source_gate_pass",false},{"full_offline_goal_pass",false}}).dump()<<'\n';
  }
  for(int id=0;id<6;++id) {
    auto p=box(id==1?7:2);if(id==3) {p.a.clear();p.b.clear();}
    std::vector<double> center(p.columns),raw(p.columns),q(p.columns);q[0]=1.;
    if(id<=1) {raw[0]=std::nextafter(.5,1.);}if(id==2) {raw[0]=.3;}
    if(id==3) {center[0]=1.;raw[0]=std::nextafter(1.,2.);}if(id==4) {raw[0]=.2;}if(id==5) {raw[0]=.5+2e-9;}
    b::WitnessBank bank(p);const auto deadline=b::Clock::now()+std::chrono::seconds(10);
    if(id!=4 && !bank.offer(center,deadline)) {return 4;}
    const auto lower=bank.bound(q,raw,deadline);
    std::cout<<J({{"record","witness_case"},{"id",id},{"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},
      {"q",q},{"raw",raw},{"offered",id==4?J::array():J::array({center})},{"witness",witness(lower)},
      {"source_gate_pass",false},{"full_offline_goal_pass",false}}).dump()<<'\n';
  }
  for(int n:{2,7}) {for(double scale:{.1,-.2}) {
    b::Matrix g=b::Matrix::Zero(2*n,n);std::vector<double> entries;
    for(int j=0;j<n;++j) {g(2*j,j)=1.;g(2*j+1,j)=-1.;}
    for(int r=0;r<g.rows();++r) {for(int j=0;j<n;++j) {entries.push_back(g(r,j));}}
    const b::Vector s=b::Vector::Ones(2*n),w=s,rp=b::Vector::Constant(2*n,.3),rd=b::Vector::Constant(n,.2);
    const b::Vector expected=b::Vector::Constant(n,scale),rc=g*expected+rp+g*(rd/2.);
    const auto deadline=b::Clock::now()+std::chrono::seconds(10);b::NewtonFactor factor(g,s,w,deadline);
    const auto step=factor.solve(rp,rd,rc,deadline);
    auto values=[](const b::Vector & v) {return std::vector<double>(v.data(),v.data()+v.size());};
    std::cout<<J({{"record","newton_case"},{"n",n},{"scale",scale},{"G",entries},{"s",values(s)},{"w",values(w)},
      {"rp",values(rp)},{"rd",values(rd)},{"rc",values(rc)},{"dx",values(step.x)},{"ds",values(step.s)},{"dw",values(step.w)}}).dump()<<'\n';
  }}
  std::cout<<J({{"record","synthetic_summary"},{"requests",8},{"supports",22},{"witness_cases",6},{"synthetic_linear_steps",4},{"actual_physical_input_read",false},
    {"source_gate_pass",false},{"full_offline_goal_pass",false}}).dump()<<'\n';std::cout.flush();return std::cout.good()?0:3;
}
