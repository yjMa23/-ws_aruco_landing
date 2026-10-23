// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "kernel.hpp"
#include "../contact_joint_dual_lift_offline/wire.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
using namespace aruco_precision_landing_cpp::correlated_union_offline;
using Json=nlohmann::json;
using aruco_precision_landing_cpp::joint_dual_lift_offline::emit;
namespace
{
Interval interval(const Json & a) {return {a.at(0).get<double>(),a.at(1).get<double>()};}
Json box(const std::vector<Interval> & values) {Json out=Json::array();for(auto a:values) {out.push_back({a.lo,a.hi});}return out;}
}
/** @brief 单次完整回放；oracle预付，输出所有访问/逐叶证书，不授源或控制资格；失败exit1。 */
int main(int argc,char ** argv)
{
  const auto start=std::chrono::steady_clock::now();
  try {
    if(argc!=2) {throw std::runtime_error("INPUT_PATH_REQUIRED");}std::ifstream file(argv[1]);Json input;file>>input;
    std::vector<Model> models;for(const auto & a:input.at("models")) {
      Model m;m.id=a.at("id");m.axis=a.at("axis");m.revision=a.at("revision");const auto & p=a.at("problem");
      m.problem.columns=p.at("columns");m.problem.a=p.at("a").get<std::vector<double>>();m.problem.b=p.at("b").get<std::vector<double>>();models.push_back(std::move(m));}
    Frame frame;const auto prepare=std::chrono::steady_clock::now();frame.synchronize(input.at("generation"),input.at("observed"),input.at("now"),input.at("deadline"),models);
    double math_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-prepare).count();int group_id=0;std::size_t visits=0,obligations=0;bool tight=true;
    for(const auto & a:input.at("groups")) {
      std::vector<Query> queries;std::map<int,Json> data;
      for(const auto & item:a.at("queries")) {Query q;q.leaf=item.at("leaf");q.revision=item.at("revision");q.q=item.at("q").get<std::vector<double>>();q.constant=interval(item.at("constant_interval"));queries.push_back(q);
        if(!data.emplace(q.leaf,item).second) {throw std::runtime_error("DUPLICATE_QUERY");}}
      const auto result=frame.solve(queries,[&](int leaf){const auto & q=data.at(leaf);return Oracle{q.at("dual").get<std::vector<double>>(),interval(q.at("lower_interval"))};},input.at("now"));
      Json pools=Json::array(),proofs=Json::array(),trace=Json::array();for(const auto & pool:result.pools) {Json weights=Json::array();for(auto w:pool.weights) {weights.push_back({w.row,w.value});}pools.push_back({{"source",pool.source},{"weights",weights}});}
      for(const auto & p:result.proofs) {proofs.push_back({{"leaf",p.leaf},{"pool",p.pool},{"upper",p.upper},{"residual",box(p.residual)}});}
      for(auto v:result.visits) {trace.push_back({{"leaf",v.leaf},{"pool",v.pool},{"before",v.before},{"lower",v.lower}});}
      emit({{"record","group"},{"id",group_id++},{"axis",a.at("axis")},{"context",a.at("context")},{"pools",pools},{"proofs",proofs},{"visits",trace},
        {"lower",result.lower},{"upper",result.upper},{"tight",result.tight},{"math_ms",result.math_ms}});
      math_ms+=result.math_ms;visits+=result.visits.size();obligations+=queries.size();tight=tight&&result.tight;if(!result.tight) {break;}
    }
    emit({{"record","summary"},{"models",models.size()},{"groups",group_id},{"visits",visits},{"obligations",obligations},{"tight",tight},
      {"pass_reduction",visits*5<=obligations},{"math_ms",math_ms},{"source_gate_pass",false},{"new_lp_calls",0},
      {"elapsed_before_summary_ms",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()}});return tight?0:1;
  } catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
