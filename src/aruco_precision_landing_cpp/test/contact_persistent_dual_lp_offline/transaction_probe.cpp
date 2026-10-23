// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "transaction.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <array>
#include <cfenv>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace p=aruco_precision_landing_cpp::persistent_dual_lp_offline;
using Json=nlohmann::json;
using Clock=p::Clock;
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::invalid_argument(why);}}
double seconds(Clock::time_point start) {return std::chrono::duration<double>(Clock::now()-start).count();}
int integer(const Json & v,int lo,int hi)
{
  need(v.is_number_integer(),"INTEGER_TYPE");const auto x=v.get<std::int64_t>();
  need(x>=lo && x<=hi,"INTEGER_RANGE");return static_cast<int>(x);
}
std::vector<double> vector(const Json & v)
{
  need(v.is_array(),"VECTOR_TYPE");std::vector<double> out;
  for(const auto & x:v) {need(x.is_number() && std::isfinite(x.get<double>()),"NONFINITE_INPUT");out.push_back(x.get<double>());}
  return out;
}
std::string digest(const void * a,std::size_t na,const void * b=nullptr,std::size_t nb=0)
{
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> c(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  unsigned char bytes[EVP_MAX_MD_SIZE];unsigned int size=0;
  need(c && EVP_DigestInit_ex(c.get(),EVP_sha256(),nullptr)==1 && EVP_DigestUpdate(c.get(),a,na)==1 &&
    EVP_DigestUpdate(c.get(),b,nb)==1 && EVP_DigestFinal_ex(c.get(),bytes,&size)==1,"SHA_FAILURE");
  std::ostringstream out;for(unsigned int k=0;k<size;++k) {out<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(bytes[k]);}return out.str();
}
Json scalar(double x) {return std::isfinite(x)?Json(x):Json(std::isnan(x)?"NaN":x>0?"+Infinity":"-Infinity");}
Json values(const std::vector<double> & v) {Json out=Json::array();for(double x:v) {out.push_back(scalar(x));}return out;}
Json interval(p::Interval x) {return Json::array({x.lo,x.hi});}
Json result(const p::Result & r,bool phase)
{
  Json cert=nullptr;
  if(r.valid || r.reason=="PHASE_UNKNOWN") {
    Json columns=Json::array();for(auto x:r.certificate.columns) {columns.push_back(interval(x));}
    cert={{"B",interval(r.certificate.rhs)},{"C",columns},{"U",phase?Json(nullptr):interval(r.certificate.upper)},
      {"S_I",phase?interval(r.certificate.physical_sum):Json(nullptr)},
      {"D",r.certificate.has_phase_lower?interval(r.certificate.phase_lower):Json(nullptr)},{"state",r.certificate.state}};
  }
  return {{"valid",r.valid},{"native_called",r.native_called},{"revision",r.revision},{"status",r.status},
    {"iterations",r.iterations},{"budget",r.budget},{"deadline",r.deadline},{"callback_error",r.callback_error},
    {"reason",r.reason},{"library_weights",values(r.library_weights)},{"weights",values(r.weights)},
    {"library_to_canonical",r.library_to_canonical},{"primal",values(r.primal)},{"basis",r.basis},{"basis_rows",r.basis_rows},
    {"certificate",cert},{"total_s",r.total_s}};
}
void emit(const Json & j) {std::cout<<j.dump()<<'\n'<<std::flush;need(static_cast<bool>(std::cout),"OUTPUT_FAILURE");}
/**
 * @brief 原完整静态case的事务重放；只产证书，不注册源或采用控制命令。
 * @param argc/argv 固定screen/battery/synthetic之一。@return 0覆盖且本次有效，1数学拒绝，2输入/IO失败。
 * @note 静态历史RHS不替代完整因果phase→coeff→cap/RHS依赖；实际数据须另冻后才执行。
 */
int run(int argc,char ** argv)
{
  const auto process=Clock::now();int cases=0,queries=0,phases=0,accepted=0,nonempty=0,empty=0,unknown=0,native=0;
  double cold=0.,later=0.;bool closed=false;
  try {
    need(argc==2,"USE_SCOPE");const std::string scope=argv[1];const bool battery=scope=="--battery",synthetic=scope=="--synthetic";
    need(battery || synthetic || scope=="--screen","BAD_SCOPE");need(std::fegetround()==FE_TONEAREST,"NEAREST_ROUNDING_REQUIRED");
    const int expected_cases=battery?2182:6,expected_queries=battery?15340:120,expected_phases=battery?1088:0;
    std::map<std::string,std::unique_ptr<p::Transaction>> transactions;std::string line;
    while(true) {
      const auto started=Clock::now();if(!std::getline(std::cin,line)) {break;}need(!closed,"TRAILING_INPUT");
      const auto x=Json::parse(line);
      if(x.at("record")=="battery_preparation_summary") {
        integer(x.at("cases"),expected_cases,expected_cases);integer(x.at("queries"),expected_queries,expected_queries);
        integer(x.at("phase_cases"),expected_phases,expected_phases);closed=true;continue;
      }
      need(x.at("record")=="joint_case" && cases<expected_cases,"CASE_RECORD");integer(x.at("id"),cases,cases);
      const int frame=integer(x.at("frame_id"),100,193);need(frame==100 || frame==193,"CASE_FRAME");
      const auto & problem=x.at("problem");p::Problem model{integer(problem.at("columns"),2,7),vector(problem.at("a")),vector(problem.at("b"))};
      need((model.columns==2 || model.columns==7) && model.b.size()<=2048 && model.a.size()==model.b.size()*model.columns,"CASE_SHAPE");
      integer(x.at("row_count"),model.b.size(),model.b.size());
      need(x.at("matrix_sha256")==digest(model.a.data(),model.a.size()*8,model.b.data(),model.b.size()*8),"MATRIX_SHA");
      need(x.at("key").is_array() && x.at("key").size()==4,"CASE_KEY");integer(x.at("key")[0],0,0);
      const int axis=integer(x.at("key")[1],0,5);integer(x.at("key")[2],0,0);integer(x.at("key")[3],0,8191);
      need((model.columns==7)==(axis==2 || axis>=4),"CASE_COORDINATES");
      integer(x.at("samples"),frame==100?93:171,frame==100?93:171);integer(x.at("rhs_revision"),0,10000);
      need(x.at("origin")== (frame==100?1005.:1009.65) && x.at("current_time")==x.at("origin") &&
        x.at("model_reference")==1000. && x.at("spec").at("reference")==1000. && x.at("spec").at("first")==1000.,"CASE_CLOCK");
      const std::string kind=x.at("kind");const bool phase=kind=="bootstrap_base" || kind=="bootstrap_refined";
      const bool state=kind=="state_100" || kind=="state_193",coefficient=kind=="precontract_100" || kind=="precontract_193";
      need(phase || state || coefficient,"CASE_KIND");need(frame==(kind=="state_193" || kind=="precontract_193"?193:100),"CASE_KIND_FRAME");
      if(!battery) {need(kind=="state_193","SCREEN_KIND");if(!synthetic) {integer(x.at("model_index"),std::array<int,6>{0,1,78,96,107,268}[cases],std::array<int,6>{0,1,78,96,107,268}[cases]);}}
      const int nq=state?20:coefficient?4:kind=="bootstrap_base" && model.columns==7?4:0;
      need(x.at("queries").is_array() && x.at("queries").size()==static_cast<std::size_t>(nq),"QUERY_COUNT");
      for(int k=0;k<nq;++k) {integer(x.at("queries")[k].at("id"),k,k);need(vector(x.at("queries")[k].at("q")).size()==static_cast<std::size_t>(model.columns),"DIRECTION_SHAPE");}
      const double validation_s=seconds(started);const auto math=Clock::now();
      auto & t=transactions[x.at("key").dump()];if(!t) {t=std::make_unique<p::Transaction>();}
      auto coordinates=x.at("spec");coordinates.erase("amplitude");
      const auto update=t->synchronize(model,cases,coordinates.dump(),Clock::now()+std::chrono::seconds(1));
      Json phase_record=nullptr;if(phase) {
        ++phases;const auto r=t->phase(cases,Clock::now()+std::chrono::seconds(1));phase_record=result(r,true);native+=r.native_called;
        nonempty+=r.valid && r.certificate.state==1;empty+=r.valid && r.certificate.state==-1;unknown+=!r.valid;
      }
      Json supports=Json::array();for(const auto & q:x.at("queries")) {
        const auto r=t->support(vector(q.at("q")),cases,Clock::now()+std::chrono::seconds(1));Json out=result(r,false);
        out["query_id"]=q.at("id");out["q"]=q.at("q");supports.push_back(out);++queries;accepted+=r.valid;native+=r.native_called;
      }
      const double math_s=seconds(math);(frame==100?cold:later)+=math_s;
      emit({{"record","joint_result"},{"proof_schema","persistent_dual_lp_v1"},{"id",cases},{"case_sha256",digest(line.data(),line.size())},
        {"matrix_sha256",x.at("matrix_sha256")},{"key",x.at("key")},{"kind",kind},{"frame_id",frame},{"samples",x.at("samples")},
        {"rhs_revision",x.at("rhs_revision")},{"phase",phase_record},{"supports",supports},
        {"update",{{"operation",update.operation},{"appended_rows",update.appended_rows},{"total_s",update.total_s}}},
        {"math_s",math_s},{"parse_and_validation_s",validation_s},{"H_s",0},{"adoptable",false},{"source_gate_pass",false},{"full_offline_goal_pass",false}});
      emit({{"record","joint_case_timing"},{"id",cases},{"case_through_result_flush_s",seconds(started)},{"H_s",0},{"adoptable",false}});++cases;
    }
    need(closed && cases==expected_cases && queries==expected_queries && phases==expected_phases,"INCOMPLETE_BATTERY");
    emit({{"record","joint_summary"},{"proof_schema","persistent_dual_lp_v1"},{"scope",scope},{"cases",cases},{"queries",queries},{"phase_cases",phases},
      {"accepted_supports",accepted},{"phase_nonempty",nonempty},{"phase_empty",empty},{"phase_unknown",unknown},{"native_solves",native},
      {"cold100_math_s",cold},{"frame193_math_s",later},{"process_through_before_summary_s",seconds(process)},
      {"H_s",0},{"adoptable",false},{"source_gate_pass",false},{"full_offline_goal_pass",false}});
    return accepted==queries && unknown==0?0:1;
  }catch(const std::exception & e) {
    std::cerr<<e.what()<<'\n';
    try {emit({{"record","joint_rejection"},{"reason",e.what()},{"cases",cases},{"queries",queries},{"H_s",0},{"adoptable",false}});}
    catch(const std::exception &) {}  // 输出自身失效时仍以拒绝码退出，不再次递归写同一流。
    return 2;
  }
}
}
int main(int argc,char ** argv) {return run(argc,argv);}
