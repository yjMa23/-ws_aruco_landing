// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "batch.hpp"
#include "wire.hpp"
#include <nlohmann/json.hpp>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace b=aruco_precision_landing_cpp::joint_dual_lift_offline;
using J=nlohmann::json;
void need(bool ok,const char * why) {if(!ok) {throw std::invalid_argument(why);}}
J interval(b::Interval v) {return J::array({v.lo,v.hi});}
J columns(const std::vector<b::Interval> & v) {J out=J::array();for(auto x:v) {out.push_back(interval(x));}return out;}
std::vector<double> vector(const J & value)
{
  need(value.is_array(),"ARRAY_REQUIRED");std::vector<double> out;
  for(const auto & x:value) {need(x.is_number() && std::isfinite(x.get<double>()),"FINITE_NUMBER");out.push_back(x.get<double>());}return out;
}
void emit(const J & x) {b::emit(x);}
/**
 * @brief 流式核六组静态输入，逐完整P批求20支持并实际输出所有成功/失败义务。
 * @param argc/argv 固定--screen；stdin必须六case及原摘要，clock沿输入合同。
 * @return 0全部批及输出时限通过；1数值/预算拒绝；2输入或输出失败。
 * @note 捕获std::exception并写stderr，无GT/source注册或控制副作用。
 */
int main(int argc,char ** argv)
{
  int cases=0,obligations=0,accepted=0,returned=0;bool closed=false,all=true;
  try {
    need(argc==2 && std::string(argv[1])=="--screen","USE_SCREEN_SCOPE");std::string line;
    while(true) {
      const auto started=b::Clock::now();if(!std::getline(std::cin,line)) {break;}need(!closed,"TRAILING_INPUT");
      const auto deadline=started+std::chrono::milliseconds(50);const auto x=J::parse(line);
      if(x.at("record")=="battery_preparation_summary") {
        need(x==J({{"record","battery_preparation_summary"},{"cases",6},{"queries",120},{"phase_cases",0}}) && cases==6,"SUMMARY_INPUT");closed=true;continue;
      }
      need(cases<6 && x.at("record")=="joint_case" && x.at("id").is_number_integer() && x.at("id")==cases,"CASE_ORDER");
      need(x.at("model_index")==std::array<int,6>{0,1,78,96,107,268}[cases] && x.at("kind")=="state_193" &&
        x.at("frame_id")==193 && x.at("current_time")==1009.65 && x.at("origin")==1009.65 && x.at("model_reference")==1000.,"ORIGINAL_CLOCK_OR_MODEL");
      need(x.at("rhs_revision").is_number_unsigned() || (x.at("rhs_revision").is_number_integer() && x.at("rhs_revision").get<std::int64_t>()>=0),"REVISION");
      const auto revision=x.at("rhs_revision").get<std::uint64_t>();const auto & raw=x.at("problem");
      need(raw.at("columns").is_number_integer(),"DIMENSION");b::Problem p{raw.at("columns").get<int>(),vector(raw.at("a")),vector(raw.at("b"))};
      need(x.at("queries").is_array() && x.at("queries").size()==20,"QUERY_COVERAGE");std::vector<b::Query> qs;
      for(int k=0;k<20;++k) {need(x.at("queries")[k].at("id")==k,"QUERY_ORDER");const auto & context=x.at("queries")[k].at("context");
        need(context.at("kind")=="current" || context.at("kind")=="future","CONTEXT_KIND");
        qs.push_back({vector(x.at("queries")[k].at("q")),context.at("kind")=="future",context.at("derivative").get<int>(),context.at("sign").get<int>(),context.at("tau").get<double>()});}
      const auto math=b::Clock::now();b::Batch engine;auto coordinates=x.at("spec");coordinates.erase("amplitude");
      engine.synchronize(p,revision,coordinates.dump(),deadline);auto result=engine.solve(qs,false,revision,deadline);
      const double math_s=std::chrono::duration<double>(b::Clock::now()-math).count();J supports=J::array();
      for(int k=0;k<20;++k) {
        const bool has=static_cast<std::size_t>(k)<result.supports.size();b::Support s=has?result.supports[k]:b::Support{};
        if(!has) {s.reason="BATCH_UNRETURNED:"+result.reason;}++obligations;returned+=has;accepted+=s.valid;
        supports.push_back({{"query_id",k},{"q",qs[k].q},{"returned",has},{"valid",s.valid},{"iterations",s.iterations},{"reason",s.reason},
          {"anchor_query_id",s.anchor_query_id},{"transferred",s.transferred},{"numeric_gate",s.numeric_gate},{"witness",{{"valid",s.witness.valid},{"numeric_gate",s.witness.numeric_gate},{"kind",s.witness.kind},{"point",s.witness.point},{"center",s.witness.center},{"tau",s.witness.tau},{"value",interval(s.witness.value)}}},{"point",s.point},{"weights",s.weights},{"B",interval(s.rhs)},{"C",columns(s.columns)},{"U",interval(s.upper)},{"L",interval(s.lower)}});
      }
      const bool ontime=b::Clock::now()<deadline;all=all && result.valid && ontime;
      emit({{"record","batch_screen_result"},{"id",cases},{"input_literal",line},{"revision",revision},{"valid",result.valid && ontime},
        {"reason",ontime?result.reason:"CASE_DEADLINE"},{"anchor_query_ids",result.anchor_query_ids},{"nonzero_anchors",result.nonzero_anchors},{"transfer_attempts",result.transfer_attempts},{"anchor_factorizations",result.anchor_factorizations},{"lift_factorizations",result.lift_factorizations},{"supports",supports},{"math_s",math_s},{"adoptable",false},
        {"source_gate_pass",false},{"full_offline_goal_pass",false}});
      const double elapsed=std::chrono::duration<double>(b::Clock::now()-started).count();const bool late=b::Clock::now()>=deadline;all=all && !late;
      emit({{"record","batch_screen_timing"},{"id",cases},{"case_through_result_flush_s",elapsed},{"late",late},{"adoptable",false}});++cases;
    }
    need(closed && cases==6 && obligations==120,"INCOMPLETE_INPUT");
    emit({{"record","batch_screen_summary"},{"cases",cases},{"obligations",obligations},{"returned",returned},{"accepted",accepted},
      {"all_batches_valid_and_ontime",all},{"adoptable",false},{"source_gate_pass",false},{"full_offline_goal_pass",false}});
    return all && accepted==120?0:1;
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 2;}
}
