// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include "wire.hpp"
namespace b=aruco_precision_landing_cpp::joint_dual_lift_offline;
using J=nlohmann::json;
J interval(b::Interval x) {return J::array({x.lo,x.hi});}
/** @brief 六固定解析例输出完整证书/失败及CBOR位型见证；不接受外部实际输入。 */
int main(int argc,char **)
{
  if(argc!=1) {return 2;}
  for(int id=0;id<6;++id) {
    const int n=id==1?7:2;b::Problem p;p.columns=n;
    for(int j=0;j<n;++j) {for(int sign:{1,-1}) {for(int k=0;k<n;++k) {p.a.push_back(sign*(j==k));}p.b.push_back(.5);}}
    if(id==4) {p.b[1]=-.75;}if(id==5) {p.b[1]=-.1;}
    std::vector<b::Query> qs;J query=J::array();
    if(id!=4) {for(int k=0;k<7;++k) {
      std::vector<double> q(n,1.);q[1]=id==2?(k-3)*.1:1.+k*.01;const int sign=id==3?-1:1;
      for(auto & x:q) {x*=sign;}const double tau=.1+.01*k;qs.push_back({q,true,0,sign,tau});
      query.push_back({{"id",k},{"q",q},{"context",{{"kind","future"},{"derivative",0},{"sign",sign},{"tau",tau}}}});
    }}
    b::Batch engine;const auto deadline=b::Clock::now()+std::chrono::seconds(10);engine.synchronize(p,1,"synthetic",deadline);auto r=engine.solve(qs,true,1,deadline);
    J supports=J::array();for(int k=0;k<static_cast<int>(r.supports.size());++k) {const auto & s=r.supports[k];J columns=J::array();for(auto c:s.columns) {columns.push_back(interval(c));}
      supports.push_back({{"query_id",k},{"q",qs[k].q},{"valid",s.valid},{"iterations",s.iterations},{"reason",s.reason},{"point",s.point},
        {"weights",s.weights},{"B",interval(s.rhs)},{"C",columns},{"U",interval(s.upper)},{"L",interval(s.lower)},{"numeric_gate",s.numeric_gate},
        {"anchor_query_id",s.anchor_query_id},{"transferred",s.transferred},{"witness",{{"valid",s.witness.valid},{"numeric_gate",s.witness.numeric_gate},
          {"kind",s.witness.kind},{"point",s.witness.point},{"center",s.witness.center},{"tau",s.witness.tau},{"value",interval(s.witness.value)}}}});
    }
    const auto & ph=r.phase;J columns=J::array();for(auto c:ph.columns) {columns.push_back(interval(c));}
    b::emit({{"record","joint_synthetic_case"},{"id",id},{"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},{"queries",query},
      {"valid",r.valid},{"reason",r.reason},{"supports",supports},{"anchor_query_ids",r.anchor_query_ids},{"nonzero_anchors",r.nonzero_anchors},{"transfer_attempts",r.transfer_attempts},{"anchor_factorizations",r.anchor_factorizations},{"lift_factorizations",r.lift_factorizations},
      {"phase",{{"state",ph.state},{"point",ph.point},{"weights",ph.weights},{"B",interval(ph.rhs)},{"C",columns},{"S_I",interval(ph.physical_sum)},{"D",interval(ph.lower)}}},
      {"source_gate_pass",false},{"full_offline_goal_pass",false}});
  }
  b::emit({{"record","wire_types"},{"integer",1},{"float",1.},{"negative_zero",-0.},{"tiny",std::nextafter(0.,1.)},{"string","你好"},{"bool",true},{"null",nullptr}});return 0;
}
