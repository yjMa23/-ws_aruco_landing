// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "rowsets.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
namespace o=aruco_precision_landing_cpp::owned_rowset_endpoint_offline;
namespace r=aruco_precision_landing_cpp::row_cone_offline;
using Json=nlohmann::json;
/** @brief 固定数学输入逐叶输出证明并flush；不链接solver/控制器，异常前缀仍保留。 */
int main(int argc,char ** argv)
{
  int completed=0;const auto begin=o::Clock::now();
  try {
    if(argc!=3||std::string(argv[1])!="--math-only") {throw std::runtime_error("MATH_ONLY_REQUIRED");}
    std::ifstream stream(argv[2]);Json input;stream>>input;
    if(input.at("kind")!="owned_current_rowsets_math_only"||input.at("models").empty()||input.at("models").size()>275) {throw std::runtime_error("FIXED_MATH_INPUT_REQUIRED");}
    const auto deadline=o::Clock::now()+std::chrono::seconds(3);
    for(const auto & item:input.at("models")) {
      const auto & p=item.at("problem");r::Model model{item.at("id"),item.at("axis"),item.at("revision"),{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()}};std::vector<r::Query> queries;
      for(const auto & q:item.at("queries")) {const auto & c=q.at("constant_interval");queries.push_back({0,q.at("revision"),q.at("q").get<std::vector<double>>(),r::Interval(c.at(0),c.at(1))});}
      auto result=o::evaluate(model,item.at("rowsets").get<std::vector<std::vector<int>>>(),queries,item.at("generation"),item.at("observed"),item.at("now"),item.at("valid_until"),deadline);Json proofs=Json::array();
      for(const auto & p:result.proofs) {Json residual=Json::array();for(auto v:p.residual) {residual.push_back({v.lo,v.hi});}proofs.push_back({{"family",p.family},{"rows",p.rows},{"weights",p.weights},{"signed_weights",p.signed_weights},{"residual",residual},{"upper",p.upper}});}
      std::cout<<Json{{"record","model"},{"id",model.id},{"axis",model.axis},{"revision",model.revision},{"proofs",proofs},{"factorizations",result.factorizations},{"trials",result.trials},{"certifications",result.certifications},{"reverse_preparations",result.reverse_preparations},{"rejected",result.rejected}}.dump()<<std::endl;++completed;
    }
    const auto elapsed=std::chrono::duration_cast<std::chrono::nanoseconds>(o::Clock::now()-begin).count();std::cout<<Json{{"record","summary"},{"models",completed},{"through_last_model_flush_ns",elapsed},{"native_calls",0},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}}.dump()<<std::endl;return 0;
  }catch(const std::exception & e) {std::cout<<Json{{"record","failure"},{"completed_models",completed},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}}.dump()<<std::endl;std::cerr<<e.what()<<'\n';return 1;}
}
