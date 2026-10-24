// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "purify.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <fstream>
#include <iostream>
using Json=nlohmann::json;
namespace p=aruco_precision_landing_cpp::positive_dual_offline;
/**
 * @brief 唯一原83个已付native dual后处理，全部原P物化/消元/认证/必要输出付费，不再求解。
 * @param argv 原绑定输入路径，含全275P及83原生返回/q/版本；不是现场发现输入。
 * @return 至少67个稀疏紧致候选为0，否则1；完整时限由独立读者判定，无源/控制副作用。
 */
int main(int argc,char ** argv)
{
  const auto start=p::Clock::now();auto core=start;aruco_precision_landing_cpp::prediction_journal_offline::Writer writer(std::cout,true);
  try {
    if(argc!=2) {throw std::invalid_argument("one fixed input required");}std::ifstream file(argv[1]);Json input;file>>input;core=p::Clock::now();
    if(input.at("models").size()!=275||input.at("jobs").size()!=83) {throw std::invalid_argument("complete275 and all83 paid returns required");}
    std::vector<p::Problem> problems;for(const auto & m:input.at("models")) {const auto & v=m.at("problem");problems.push_back({v.at("columns"),v.at("a").get<std::vector<double>>(),v.at("b").get<std::vector<double>>()});}
    const auto deadline=core+std::chrono::seconds(1);int valid=0,tight=0;double kernel=0.;
    for(std::size_t id=0;id<input.at("jobs").size();++id) {const auto & j=input.at("jobs").at(id);const int model=j.at("model");const auto q=j.at("q").get<std::vector<double>>(),dual=j.at("dual").get<std::vector<double>>();const auto r=p::purify(problems.at(model),q,dual,j.at("native_bound"),deadline);valid+=r.valid;tight+=r.valid&&r.tight&&!r.rows.empty();kernel+=r.total_s;
      Json residual=Json::array();for(auto x:r.residual) {residual.push_back({x.lo,x.hi});}
      writer.write({{"record","purified"},{"id",id},{"source",j.at("source")},{"model",model},{"model_id",input.at("models").at(model).at("id")},{"revision",input.at("models").at(model).at("revision")},{"q",q},{"valid",r.valid},{"tight",r.tight},{"reason",r.reason},
        {"rows",r.rows},{"weights",r.weights},{"residual",residual},{"upper",r.valid?Json(r.upper):Json(nullptr)},{"steps",r.steps},{"pivots",r.pivots},{"zero_steps",r.zero_steps},{"erased_weight_max",r.erased_weight_max},{"total_s",r.total_s}});
    }
    writer.write({{"record","summary"},{"attempted",83},{"valid",valid},{"tight_nonempty",tight},{"kernel_s",kernel},{"native_calls",0},{"only_paid_dual_postprocessing",true},{"candidate_gate",tight>=67},{"H_s",0},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}},true);
    const auto end=p::Clock::now();std::cerr<<Json{{"record","timing"},{"dom_ms",std::chrono::duration<double,std::milli>(core-start).count()},{"core_inclusive_ms",std::chrono::duration<double,std::milli>(end-core).count()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(end-start).count()}}.dump()<<'\n';return tight>=67?0:1;
  }catch(const std::exception & e) {writer.write({{"record","failure"},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}},true);std::cerr<<Json{{"record","failure"},{"reason",e.what()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(p::Clock::now()-start).count()}}.dump()<<'\n';return 1;}
}
