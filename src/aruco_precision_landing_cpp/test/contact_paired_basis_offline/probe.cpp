// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "paired.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include <fstream>
#include <future>
#include <iostream>
#include <memory>
#include <sstream>
namespace q=aruco_precision_landing_cpp::physical_interpolation_offline;
namespace p=aruco_precision_landing_cpp::paired_basis_offline;
namespace j=aruco_precision_landing_cpp::prediction_journal_offline;
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
namespace f=aruco_precision_landing_cpp::persistent_forest_offline;
using Json=nlohmann::json;
using Clock=q::d::Clock;
namespace
{
Json intervals(const std::vector<p::I> & values) {Json out=Json::array();for(auto x:values) {out.push_back({x.lo,x.hi});}return out;}
q::Result owner(const q::Axis & axis,int sign,Clock::time_point core,Clock::time_point end)
{
  q::Result out;out.begin_ms=std::chrono::duration<double,std::milli>(Clock::now()-core).count();out.upper=-INFINITY;std::ostringstream stream;j::Writer writer(stream,true);int group=0;
  try {
    writer.write({{"record","owner_begin"},{"axis",axis.axis},{"sign",sign},{"models",axis.models.size()},{"begin_ms",out.begin_ms}});std::vector<std::unique_ptr<p::Basis>> bases;
    for(std::size_t leaf=0;leaf<axis.models.size();++leaf) {bases.push_back(std::make_unique<p::Basis>(axis.models[leaf],end));const auto & b=bases.back()->preparation();
      writer.write({{"record","pair_basis"},{"leaf",leaf},{"id",axis.models[leaf].id},{"revision",axis.models[leaf].revision},{"ready",b.ready},{"reason",b.reason},{"pairs",b.pairs},{"scale",b.scale},{"total_s",b.total_s}});}
    std::array<std::vector<double>,2> highs;
    for(int endpoint=0;endpoint<2;++endpoint) {const double tau=endpoint?axis.b:axis.a;const auto & queries=axis.queries[sign==1][endpoint];Json metadata=Json::array();
      for(std::size_t leaf=0;leaf<queries.size();++leaf) {const auto & query=queries[leaf];metadata.push_back({{"leaf",leaf},{"id",axis.models[leaf].id},{"revision",query.revision},{"q",query.q},{"pad",axis.pads[endpoint][leaf]},{"constant_interval",{query.constant.lo,query.constant.hi}}});}
      writer.write({{"record","directions"},{"group",group},{"axis",axis.axis},{"tau",tau},{"sign",sign},{"derivative",0},{"queries",metadata}});double high=-INFINITY;highs[endpoint].resize(queries.size());
      for(std::size_t leaf=0;leaf<queries.size();++leaf) {const auto result=bases[leaf]->support(queries[leaf],end);++out.upper_calls;
        writer.write({{"record","proposal"},{"group",group},{"leaf",leaf},{"id",axis.models[leaf].id},{"revision",queries[leaf].revision},{"q",queries[leaf].q},{"valid",result.valid},{"unitbox",result.unitbox},{"reason",result.reason},
          {"rows",result.rows},{"weights",result.weights},{"signed_coefficients",result.signed_coefficients},{"residual",intervals(result.residual)},{"upper",result.valid?Json(result.upper):Json(nullptr)},{"total_s",result.total_s}});
        if(!result.valid) {throw std::runtime_error(result.reason);}highs[endpoint][leaf]=result.upper;high=std::max(high,result.upper);
      }
      writer.write({{"record","proposal_group"},{"group",group},{"proposals",queries.size()},{"upper",high},{"LP_lower",nullptr}});++group;
    }
    for(std::size_t leaf=0;leaf<axis.models.size();++leaf) {const double high=q::c::maximum(highs[0][leaf],highs[1][leaf],axis.curvature[leaf],p::I(axis.b)-p::I(axis.a));out.upper=std::max(out.upper,high);++out.curves;
      writer.write({{"record","physical_interpolation"},{"leaf",leaf},{"id",axis.models[leaf].id},{"revision",axis.models[leaf].revision},{"curvature",axis.curvature[leaf]},{"upper",high}});}
    out.complete=true;writer.write({{"record","owner_end"},{"axis",axis.axis},{"sign",sign},{"groups",group},{"proposals",out.upper_calls},{"interpolation_obligations",out.curves},{"upper",out.upper},{"native_calls",0},{"source_gate_pass",false},{"adoptable",false}},true);
  }catch(const std::exception & e) {writer.write({{"record","owner_failure"},{"axis",axis.axis},{"sign",sign},{"group",group},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}},true);}
  out.groups=group;out.journal=stream.str();out.finish_ms=std::chrono::duration<double,std::milli>(Clock::now()-core).count();return out;
}
}
/**
 * @brief 原275/P/真实1100方向的原行对提案必要审计，全部准备/证书/输出完整付费。
 * @param argv 原白名单输入，无档案point/λ/L/GT；父严格L仅由独立读者作诊断。
 * @return 全提案完整有效为0，否则1；不代表覆盖/成本/源/窗口或控制通过。
 */
int main(int argc,char ** argv)
{
  const auto start=Clock::now();auto core=start;j::Writer writer(std::cout,true);
  try {
    if(argc!=2) {throw std::invalid_argument("one fixed input required");}std::ifstream file(argv[1]);Json input;file>>input;core=Clock::now();const auto end=core+std::chrono::seconds(1);
    const double origin=input.at("origin"),a=input.at("a"),b=input.at("b");if(origin!=1009.65||a!=.155||b!=.160||input.at("axes").size()!=6||input.at("reference_axes").size()!=6) {throw std::invalid_argument("fixed complete case required");}
    std::array<q::Axis,6> axes;std::size_t models=0;for(int axis=0;axis<6;++axis) {axes[axis]=q::prepare(input.at("axes").at(axis),input.at("reference_axes").at(axis),origin,a,b);if(axes[axis].axis!=axis) {throw std::invalid_argument("ordered axes");}models+=axes[axis].models.size();}if(models!=275) {throw std::invalid_argument("all275 required");}
    writer.write({{"record","setup"},{"kind","PAIRED_BASIS_INITIAL_PROPOSAL"},{"origin",origin},{"a",a},{"b",b},{"models",models},{"owners",12},{"paid_L_in_runtime_input",false},{"not_full_LP_curve_bound",true}});
    std::array<std::future<q::Result>,12> futures;for(int id=0;id<12;++id) {futures[id]=std::async(std::launch::async,[&,id] {return owner(axes[id/2],id%2*2-1,core,end);});}
    std::array<q::Result,12> results;bool complete=true;int groups=0,proposals=0,curves=0;for(int id=0;id<12;++id) {results[id]=futures[id].get();complete&=results[id].complete;groups+=results[id].groups;proposals+=results[id].upper_calls;curves+=results[id].curves;}
    const double joined=std::chrono::duration<double,std::milli>(Clock::now()-core).count();for(int id=0;id<12;++id) {const auto & r=results[id];if(r.journal.size()<8||r.journal.compare(0,8,"CPJCB001")) {throw std::runtime_error("owner journal");}
      std::cout.write(r.journal.data()+8,r.journal.size()-8);writer.write({{"record","owner_clock"},{"axis",id/2},{"sign",id%2*2-1},{"begin_ms",r.begin_ms},{"finish_ms",r.finish_ms},{"complete",r.complete}});}
    bool improved=false;
    if(complete) {const auto baseline=f::continuous_snapshot(input.at("reference_axes"),origin,n::Envelope{},true);const auto & old=baseline.at("cells").at(31);n::Cell cell{};cell.left=a;cell.right=b;Json upper=Json::array();
      for(int axis=0;axis<6;++axis) {for(int d=0;d<3;++d) {cell.error[axis][d]=p::I(old.at("axis_error").at(axis).at(d).at(0).get<double>(),old.at("axis_error").at(axis).at(d).at(1).get<double>());}cell.error[axis][0]=p::I(-results[2*axis].upper,results[2*axis+1].upper);upper.push_back({results[2*axis].upper,results[2*axis+1].upper});}
      n::state_error_balls(cell,baseline.at("rate").at(0),baseline.at("rate").at(1));std::array<p::I,3> angles;for(int axis=0;axis<3;++axis) {angles[axis]=n::quadratic_reference(axes[axis+3].mean,0,p::I(a,b))+p::I(-2e-10,2e-10);}const double budget=f::ideal_gap_budget(angles,cell);improved=budget<.005&&old.at("ideal_gap_budget_m").get<double>()-budget>=.0005;Json errors=Json::array();
      for(const auto & axis:cell.error) {Json row=Json::array();for(auto error:axis) {row.push_back({error.lo,error.hi});}errors.push_back(row);}
      writer.write({{"record","comparison"},{"baseline",baseline},{"new_cell",{{"start",a},{"end",b},{"axis_error",errors},{"balls",cell.balls},{"ideal_gap_budget_m",budget}}},{"upper",upper},{"geometry_gate",improved},{"new_complete_window_executed",false}});
    }
    writer.write({{"record","summary"},{"all_owners_complete",complete},{"owners",12},{"groups",groups},{"proposals",proposals},{"interpolation_obligations",curves},{"joined_ms",joined},{"geometry_gate",improved},{"native_calls",0},{"strict_calls",0},{"H_s",0},{"source_gate_pass",false},{"adoptable",false},{"full_offline_goal_pass",false}},true);
    const auto finish=Clock::now();std::cerr<<Json{{"record","timing"},{"dom_ms",std::chrono::duration<double,std::milli>(core-start).count()},{"core_inclusive_ms",std::chrono::duration<double,std::milli>(finish-core).count()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(finish-start).count()}}.dump()<<'\n';return complete?0:1;
  }catch(const std::exception & e) {writer.write({{"record","failure"},{"reason",e.what()},{"source_gate_pass",false},{"adoptable",false}},true);std::cerr<<Json{{"record","failure"},{"reason",e.what()},{"internal_inclusive_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()}}.dump()<<'\n';return 1;}
}
