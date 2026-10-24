// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_demand_witness_offline/backend.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <fstream>
#include <iostream>
using namespace aruco_precision_landing_cpp::demand_witness_offline;
using Json=nlohmann::json;
namespace
{
Json intervals(const std::vector<Interval> & a) {Json out=Json::array();for(auto v:a) {out.push_back({v.lo,v.hi});}return out;}
Json native(const aruco_precision_landing_cpp::native_support_offline::Result & r)
{return {{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",r.primal},{"dual",r.dual},{"bound",r.valid?Json(r.certified_bound):Json(nullptr)},
  {"prepare_s",r.prepare_s},{"solve_s",r.solve_s},{"certify_s",r.certify_s},{"total_s",r.total_s}};}
Json raw(const aruco_precision_landing_cpp::query_slot_offline::Result & r)
{
  const auto & c=r.certificate;const auto & b=r.fallback;
  return {{"upper",r.upper},{"rows",std::vector<int>(c.rows.begin(),c.rows.begin()+c.size)},{"weights",std::vector<double>(c.weights.begin(),c.weights.begin()+c.size)},
    {"sparse_bound",c.bound},{"cached",r.cached},{"used_fallback",r.used_fallback},{"backend_attempted",b.backend_attempted},{"used_backend",b.used_backend},
    {"backend_basis_prepared",r.backend_basis_prepared},{"new_rows_checked",r.new_rows_checked},{"total_s",r.total_s},
    {"check_s",r.check_s},{"certify_s",r.certify_s},{"retighten_s",r.retighten_s},
    {"fallback",{{"stop",static_cast<int>(b.stop)},{"pivots",b.pivots},{"clipped",b.clipped},{"primal",b.primal},{"max_violation",std::isfinite(b.max_violation)?Json(b.max_violation):Json(nullptr)},{"total_s",b.total_s}}},
    {"backend",b.backend_attempted?native(b.backend):Json(nullptr)}};
}
}
/**
 * @brief 新选择路径的单叶冷pair，首负向upper不请求lower，正向才核严格点；仅静态根因门。
 * @param argv 唯一白名单输入路径，含原全P/q/常数，无旧点或λ。
 * @return 成功且紧为0；任一异常/非紧为1，原始前缀与错误/耗时保留。
 * @note 全部构造/解析/调用/编码/flush在计时内，无ROS/源/控制或GT副作用。
 */
int main(int argc,char ** argv)
{
  const auto start=Clock::now();aruco_precision_landing_cpp::prediction_journal_offline::Writer writer(std::cout,true);int group=0;
  try {
    if(argc!=2) {throw std::invalid_argument("one input required");}std::ifstream in(argv[1]);Json data;in>>data;
    const auto & m=data.at("model"), & p=m.at("problem");std::vector<Model> models{{m.at("id"),m.at("axis"),m.at("revision"),{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()}}};
    if(data.at("queries").size()!=2) {throw std::invalid_argument("two queries required");}Backend backend(models);const auto deadline=start+std::chrono::seconds(1);bool tight=false;
    for(const auto & query:data.at("queries")) {
      const auto q=query.at("q").get<std::vector<double>>();const auto u=backend.upper(0,q,deadline);
      writer.write({{"record","upper"},{"group",group},{"leaf",0},{"q",q},{"revision",models[0].revision},{"admitted",u.oracle.admitted},{"reason",u.reason},{"weights",u.oracle.weights},
        {"numeric",u.numeric},{"full_backend_certificate",u.full_backend_certificate},{"raw",raw(u.raw)},{"total_s",u.total_s}});
      if(!u.oracle.admitted) {throw std::runtime_error(u.reason);}
      if(group==1) {
        const auto l=backend.lower(0,q,deadline);const auto & w=l.witness;
        writer.write({{"record","lower"},{"group",group},{"leaf",0},{"q",q},{"revision",models[0].revision},{"admitted",l.admitted},{"reason",l.reason},{"phase_called",l.phase_called},
          {"phase",l.phase_called?native(l.phase):Json(nullptr)},{"bound_raw",l.bound_raw},{"point_interval",intervals(l.point)},{"total_s",l.total_s},
          {"witness",{{"valid",w.valid},{"numeric_gate",w.numeric_gate},{"kind",w.kind},{"point",w.point},{"center",w.center},{"tau",w.tau},{"value",{w.value.lo,w.value.hi}}}}});
        if(!l.admitted) {throw std::runtime_error(l.reason);}
        const int n=models[0].problem.columns;const auto & problem=models[0].problem;const auto c=query.at("constant_interval");Interval upper(c.at(0).get<double>(),c.at(1).get<double>());std::vector<Interval> columns(n);
        Json rows=Json::array(),weights=Json::array();for(std::size_t i=0;i<u.oracle.weights.size();++i) {
          const double weight=u.oracle.weights[i];if(!std::isfinite(weight) || weight<0.) {throw std::runtime_error("nonnegative finite multiplier required");}if(weight==0.) {continue;}
          rows.push_back(i);weights.push_back(weight);upper=upper+Interval(weight)*Interval(i<problem.b.size()?problem.b[i]:1.);
          for(int k=0;k<n;++k) {const int j=i<problem.b.size()?0:static_cast<int>(i-problem.b.size());const double a=i<problem.b.size()?problem.a[i*n+k]:(j/2==k?(j%2?-1.:1.):0.);columns[k]=columns[k]+Interval(weight)*Interval(a);}
        }
        std::vector<Interval> residual;for(int k=0;k<n;++k) {residual.push_back(Interval(q[k])-columns[k]);upper=upper+Interval(residual.back().magnitude());}
        const double lower=(Interval(c.at(0).get<double>(),c.at(1).get<double>())+Interval(w.value.lo)).lo;
        tight=upper.hi-lower<=1e-9*std::max(1.,std::abs(lower));writer.write({{"record","proof"},{"group",group},{"rows",rows},{"weights",weights},{"residual",intervals(residual)},{"upper",upper.hi},{"lower",lower},{"tight",tight}});
      }++group;
    }
    writer.write({{"record","summary"},{"groups",group},{"tight",tight},{"H_s",0},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}},true);
    std::cerr<<Json{{"record","timing"},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()},{"tight",tight}}.dump()<<'\n';return tight?0:1;
  }catch(const std::exception & e) {writer.write({{"record","failure"},{"group",group},{"reason",e.what()},{"source_gate_pass",false}},true);std::cerr<<Json{{"record","failure"},{"reason",e.what()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()}}.dump()<<'\n';return 1;}
}
