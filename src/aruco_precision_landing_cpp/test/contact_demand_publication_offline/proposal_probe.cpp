// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_row_cone_offline/kernel.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
namespace r=aruco_precision_landing_cpp::row_cone_offline;
using Json=nlohmann::json;
namespace
{
Json intervals(const std::vector<r::Interval> & values) {Json out=Json::array();for(auto v:values) {out.push_back({v.lo,v.hi});}return out;}
std::vector<r::Query> queries(const Json & values)
{
  std::vector<r::Query> out;for(const auto & v:values) {const auto & c=v.at("constant_interval");out.push_back({v.at("leaf"),v.at("revision"),v.at("q").get<std::vector<double>>(),r::Interval(c.at(0).get<double>(),c.at(1).get<double>())});}return out;
}
}
/**
 * @brief 仅用于合成单元夹具的proposal数值导出；指定的解析oracle不是现场源证据。
 * @param argv 一个显式synthetic夹具路径，内含原P/解析发现及请求。
 * @return 合法导出0，错误1；不运行LP/控制器，不授源/非空/采用资格。
 */
int main(int argc,char ** argv)
{
  try {
    if(argc!=2) {throw std::invalid_argument("synthetic fixture path required");}std::ifstream input(argv[1]);Json data;input>>data;
    if(data.at("synthetic")!=true) {throw std::invalid_argument("synthetic only");}
    std::vector<r::Model> models;for(const auto & v:data.at("models")) {const auto & p=v.at("problem");models.push_back({v.at("id"),v.at("axis"),v.at("revision"),{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()}});}
    r::Frame frame;frame.synchronize(1,1.,1.,1.05,models);const auto deadline=r::Clock::now()+std::chrono::seconds(1);int group=0,calls=0;
    for(const auto & g:data.at("discoveries")) {const auto q=queries(g.at("queries"));const auto result=frame.solve(group++,q,[&](int leaf) {++calls;const auto & v=g.at("oracles").at(leaf);r::Oracle o;o.admitted=true;o.weights=v.at("weights").get<std::vector<double>>();for(double x:v.at("point").get<std::vector<double>>()) {o.point.emplace_back(x);}return o;},1.,deadline,{},true,false,true);
      if(!result.tight) {throw std::runtime_error("synthetic discovery not tight");}}
    Json families=Json::array();for(const auto & f:frame.families()) {families.push_back({{"axis",f.axis},{"columns",f.columns},{"original_rows",f.rows},{"rows",f.ids}});}
    Json results=Json::array();for(const auto & values:data.at("proposals")) {const auto out=frame.proposal(queries(values),1.,deadline);Json proofs=Json::array();for(const auto & p:out.proofs) {proofs.push_back({{"leaf",p.leaf},{"family",p.family},{"rows",p.rows},{"weights",p.weights},{"signed_weights",p.signed_weights},{"residual",intervals(p.residual)},{"upper",p.upper}});}
      results.push_back({{"proofs",proofs},{"upper",out.upper},{"tight",out.tight},{"lower",nullptr},{"lower_leaf",out.lower_leaf},{"visits",out.visits.size()},{"lower_requests",out.lower_requests.size()},{"factorizations",out.factorizations},{"trials",out.trials},{"proof_certifications",out.proof_certifications}});}
    std::cout<<Json{{"synthetic",true},{"families",families},{"results",results},{"synthetic_oracle_calls",calls},{"native_calls",0},{"source_gate_pass",false},{"adoptable",false}}.dump()<<'\n';return 0;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
