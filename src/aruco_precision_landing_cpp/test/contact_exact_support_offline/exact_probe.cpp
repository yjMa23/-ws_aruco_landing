// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "exact_support.hpp"
#include "../contact_native_forest_offline/forest.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <array>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>

namespace p=aruco_precision_landing_cpp::exact_support_offline;
namespace nf=aruco_precision_landing_cpp::native_forest_offline;
using Json=nlohmann::json;
using Clock=std::chrono::steady_clock;
namespace
{
void need(bool ok,const char * reason) {if(!ok) {throw std::invalid_argument(reason);}}
double seconds(Clock::time_point start) {return std::chrono::duration<double>(Clock::now()-start).count();}
std::string sha(const std::string & text)
{
  unsigned char value[EVP_MAX_MD_SIZE];unsigned int size=0;
  const auto free=[](EVP_MD_CTX * c) {EVP_MD_CTX_free(c);};std::unique_ptr<EVP_MD_CTX,decltype(free)> c(EVP_MD_CTX_new(),free);
  need(c && EVP_DigestInit_ex(c.get(),EVP_sha256(),nullptr)==1 && EVP_DigestUpdate(c.get(),text.data(),text.size())==1 && EVP_DigestFinal_ex(c.get(),value,&size)==1,"SHA_FAILURE");
  std::ostringstream out;for(unsigned int k=0;k<size;++k) {out<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(value[k]);}return out.str();
}
int integer(const Json & x,int low,int high)
{
  need(x.is_number_integer(),"INTEGER_TYPE");
  if(x.is_number_unsigned()) {const auto v=x.get<std::uint64_t>();need(v>=static_cast<std::uint64_t>(low) && v<=static_cast<std::uint64_t>(high),"INTEGER_RANGE");return static_cast<int>(v);}
  const auto v=x.get<std::int64_t>();need(v>=low && v<=high,"INTEGER_RANGE");return static_cast<int>(v);
}
Json number(double x) {return std::isfinite(x)?Json(x):std::isnan(x)?Json("NaN"):Json(x>0?"+Infinity":"-Infinity");}
Json values(const std::vector<double> & x) {Json out=Json::array();for(double v:x) {out.push_back(number(v));}return out;}
Json raw(const p::n::Result & r)
{return {{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",values(r.primal)},{"dual",values(r.dual)},
    {"certified_bound",number(r.certified_bound)},{"prepare_s",number(r.prepare_s)},{"solve_s",number(r.solve_s)},{"certify_s",number(r.certify_s)},{"total_s",number(r.total_s)}};}
Json phase_json(const p::PhaseResult & r,const p::Candidate & candidate)
{
  Json retry=nullptr;if(r.retry_attempted) {retry={{"raw",raw(r.retry.raw)},{"mapped",raw(r.retry.mapped)},{"row_scales",values(r.retry.row_scales)},{"objective_scale",number(r.retry.objective_scale)},{"whole_s",r.retry.whole_s}};}
  return {{"state",r.state},{"reason",r.reason},{"point",values(r.point)},{"weights",values(r.weights)},{"bound",std::isfinite(r.bound)?Json(r.bound):Json(nullptr)},
    {"ls_certified",r.ls_certified},{"backend_attempted",r.backend_attempted},{"backend",r.backend_attempted?raw(r.backend):Json(nullptr)},
    {"retry_attempted",r.retry_attempted},{"retry",retry},{"candidate",{{"point",values(candidate.point)},{"rank",candidate.rank},{"total_s",candidate.total_s}}},{"total_s",r.total_s}};
}
Json support_json(const p::SupportResult & r,const Json & input)
{
  const auto & d=r.discovery;
  const std::string accepted=!r.valid?"NONE":r.exact.valid?"EXACT_BASIS_CONSTRUCTION":r.selected_backend?(r.guard_backend_attempted?"GUARD_BACKEND":"DISCOVERY_BACKEND"):r.reason=="ZERO_DIRECTION"?"ZERO_DIRECTION":"DISCOVERY_BASIS";
  return {{"query_id",input.at("id")},{"q",input.at("q")},{"valid",r.valid},{"reason",r.reason},{"accepted_source",accepted},
    {"rows",r.rows},{"weights",values(r.weights)},{"raw_rows",r.raw_rows},{"raw_lambda",values(r.raw_lambda)},{"raw_primal",values(r.raw_primal)},{"primal",values(r.primal)},
    {"bound",r.valid?number(r.bound):Json(nullptr)},{"discovery",{{"stop",static_cast<int>(d.stop)},{"pivots",d.pivots},{"initial",d.initial},
      {"backend_attempted",d.backend_attempted},{"backend",d.backend_attempted?raw(d.backend):Json(nullptr)},
      {"basis_s",d.basis_s},{"scan_s",d.scan_s},{"pivot_s",d.pivot_s},{"certify_s",d.certify_s},{"total_s",d.total_s}}},
    {"exact",{{"attempted",r.exact.attempted},{"valid",r.exact.valid},{"reason",r.exact.reason},{"rows",r.exact.rows},{"lambda_exact",r.exact.lambda_exact},{"weights",values(r.exact.weights)},{"positive_underflow",r.exact.positive_underflow},{"bound",std::isfinite(r.exact.bound)?Json(r.exact.bound):Json(nullptr)},{"total_s",r.exact.total_s}}},{"guard_backend_attempted",r.guard_backend_attempted},{"guard_backend",r.guard_backend_attempted?raw(r.guard_backend):Json(nullptr)},{"total_s",r.total_s}};
}
std::vector<double> finite_vector(const Json & value)
{
  need(value.is_array(),"VECTOR_TYPE");std::vector<double> out;
  for(const auto & v:value) {need(v.is_number(),"VECTOR_NUMBER");const double x=v;need(std::isfinite(x),"NONFINITE_INPUT");out.push_back(x);}return out;
}

/**
 * @brief 在固定静态电池上独立构造精确非负支持证书并保留数值发现/唯一回退；不发布源或控制。
 * @param argc/argv 固定--joint/--control与--screen/--battery两个参数。
 * @return 0仅固定数量且本次所有数学候选有证书；1数值拒绝，2协议/IO失败。
 * @note 输入完整模型保存在已绑定case文件，输出只引用其SHA，非实际source初始化成本。
 */
int run(int argc,char ** argv)
{
  const auto process=Clock::now();int cases=0,queries=0,phases=0,valid=0,nonempty=0,empty=0,unknown=0,ls=0;double cold_math=0.,later_math=0.;bool closed=false;
  try {
    need(argc==3,"USE_MODE_AND_SCOPE");const std::string mode=argv[1],scope=argv[2];const bool joint=mode=="--joint",screen=scope=="--screen";
    need(joint || mode=="--control","BAD_MODE");need(screen || scope=="--battery","BAD_SCOPE");need(std::fegetround()==FE_TONEAREST,"NEAREST_ROUNDING_REQUIRED");
    const int expected_cases=screen?6:2182,expected_queries=screen?120:15340,expected_phases=screen?0:1088;
    struct Saved {std::string coordinates;std::vector<int> rows;std::vector<double> targets;p::Candidate value;};std::map<std::string,Saved> candidates;
    std::string line;
    while(true) {
      const auto case_started=Clock::now();if(!std::getline(std::cin,line)) {break;}need(!closed,"TRAILING_INPUT");const auto parsed=Clock::now();const auto x=Json::parse(line);const double parse_s=seconds(parsed);
      if(x.at("record")=="battery_preparation_summary") {
        integer(x.at("cases"),expected_cases,expected_cases);integer(x.at("queries"),expected_queries,expected_queries);integer(x.at("phase_cases"),expected_phases,expected_phases);closed=true;continue;
      }
      need(x.at("record")=="joint_case","CASE_RECORD");integer(x.at("id"),cases,cases);need(cases<expected_cases,"EXCESS_CASE");
      const int frame=integer(x.at("frame_id"),100,193);need(frame==100 || frame==193,"CASE_FRAME");const auto & problem=x.at("problem");
      p::n::Problem model{integer(problem.at("columns"),2,7),finite_vector(problem.at("a")),finite_vector(problem.at("b"))};need(model.columns==2 || model.columns==7,"CASE_DIMENSIONS");
      need(model.a.size()==model.b.size()*model.columns && model.b.size()<=2048,"CASE_SHAPE");integer(x.at("row_count"),model.b.size(),model.b.size());
      need(x.at("matrix_sha256")==nf::stored_matrix_sha256(model),"CASE_MATRIX_SHA");need(x.at("key").is_array() && x.at("key").size()==4,"CASE_KEY");
      integer(x.at("key")[0],0,0);const int axis=integer(x.at("key")[1],0,5);integer(x.at("key")[2],0,0);integer(x.at("key")[3],0,8191);
      integer(x.at("samples"),frame==100?93:171,frame==100?93:171);integer(x.at("rhs_revision"),0,10000);
      need(x.at("origin")== (frame==100?1005.:1009.65) && x.at("current_time")==x.at("origin") && x.at("model_reference")==1000. && x.at("spec").at("reference")==1000. && x.at("spec").at("first")==1000.,"CASE_CLOCK");
      const std::string kind=x.at("kind");const bool is_phase=kind=="bootstrap_base" || kind=="bootstrap_refined";
      const bool state=kind=="state_100" || kind=="state_193",coefficient=kind=="precontract_100" || kind=="precontract_193";
      need(is_phase || state || coefficient,"CASE_KIND");need(frame==(kind=="state_193" || kind=="precontract_193"?193:100),"CASE_KIND_FRAME");
      if(screen) {need(kind=="state_193" && integer(x.at("model_index"),0,274)==std::array<int,6>{0,1,78,96,107,268}[cases],"SCREEN_SELECTION");}
      need((model.columns==7)==(axis==2 || axis>=4),"CASE_AXIS_COORDINATES");need(x.at("queries").is_array(),"QUERIES_SHAPE");
      const int number_queries=state?20:coefficient?4:kind=="bootstrap_base" && model.columns==7?4:0;need(x.at("queries").size()==static_cast<std::size_t>(number_queries),"CASE_QUERY_COUNT");
      for(int k=0;k<number_queries;++k) {const auto & q=x.at("queries")[k];integer(q.at("id"),k,k);need(finite_vector(q.at("q")).size()==static_cast<std::size_t>(model.columns),"DIRECTION_SHAPE");}
      const double validation_s=seconds(case_started)-parse_s;const auto math_started=Clock::now();Json phase_record=nullptr;
      if(is_phase) {
        ++phases;p::Candidate candidate;
        if(joint) {
          const auto & c=x.at("candidate");auto coordinates=x.at("spec");coordinates.erase("amplitude");need(c.at("coordinates_sha256")==sha(coordinates.dump()) && c.at("node")==x.at("key"),"CANDIDATE_COORDINATES");
          std::vector<int> rows;for(const auto & row:c.at("observation_rows")) {rows.push_back(integer(row,0,model.b.size()-1));}const auto targets=finite_vector(c.at("targets"));const auto key=c.at("node").dump();
          if(kind=="bootstrap_base") {need(!candidates.count(key),"DUPLICATE_PHASE_NODE");candidate=p::make_candidate(model,rows,targets);candidates.emplace(key,Saved{c.at("coordinates_sha256"),rows,targets,candidate});}
          else {const auto found=candidates.find(key);need(found!=candidates.end(),"REFINED_WITHOUT_BASE");if(found->second.coordinates==c.at("coordinates_sha256") && found->second.rows==rows && found->second.targets==targets) {candidate=found->second.value;candidate.total_s=0.;}}
        }
        const auto r=p::phase(model,candidate,!joint);nonempty+=r.state==1;empty+=r.state==-1;unknown+=r.state==0;ls+=r.ls_certified;phase_record=phase_json(r,candidate);
      } else {need(x.at("candidate").is_null(),"UNEXPECTED_PHASE_CANDIDATE");}
      Json results=Json::array();
      if(number_queries) {p::Stream stream(model,joint);for(const auto & q:x.at("queries")) {
          p::SupportResult r;try {r=stream.support(q.at("q").get<std::vector<double>>());}catch(const std::exception & e) {r.reason=std::string("QUERY_EXCEPTION: ")+e.what();}
          valid+=r.valid;++queries;results.push_back(support_json(r,q));
      }}
      const double math_s=seconds(math_started);(frame==100?cold_math:later_math)+=math_s;
      Json result={{"record","joint_result"},{"proof_schema","contact_exact_basis_v1"},{"id",cases},{"mode",joint?"joint":"control"},{"case_sha256",sha(line)},{"matrix_sha256",x.at("matrix_sha256")},
        {"key",x.at("key")},{"kind",kind},{"frame_id",frame},{"samples",x.at("samples")},{"rhs_revision",x.at("rhs_revision")},
        {"phase",phase_record},{"supports",results},{"math_s",math_s},{"parse_s",parse_s},{"validation_s",validation_s},
        {"rows_namespace","full_then_implicit_box"},{"H_s",0},{"source_gate_pass",false},{"full_offline_goal_pass",false},{"adoptable",false}};
      std::cout<<result.dump()<<'\n'<<std::flush;need(static_cast<bool>(std::cout),"OUTPUT_FAILURE");
      std::cout<<Json{{"record","joint_case_timing"},{"id",cases},{"case_through_result_flush_s",seconds(case_started)},{"H_s",0},{"adoptable",false}}.dump()<<'\n'<<std::flush;need(static_cast<bool>(std::cout),"OUTPUT_FAILURE");++cases;
    }
    need(closed && cases==expected_cases && queries==expected_queries && phases==expected_phases,"INCOMPLETE_BATTERY");
    std::cout<<Json{{"record","joint_summary"},{"proof_schema","contact_exact_basis_v1"},{"mode",joint?"joint":"control"},{"scope",screen?"screen":"battery"},{"cases",cases},{"queries",queries},{"phase_cases",phases},
      {"accepted_supports",valid},{"phase_nonempty",nonempty},{"phase_empty",empty},{"phase_unknown",unknown},{"ls_certified",ls},
      {"cold100_math_s",cold_math},{"frame193_math_s",later_math},{"process_through_before_summary_s",seconds(process)},
      {"H_s",0},{"source_gate_pass",false},{"full_offline_goal_pass",false},{"adoptable",false}}.dump()<<'\n'<<std::flush;need(static_cast<bool>(std::cout),"OUTPUT_FAILURE");return valid==queries && unknown==0?0:1;
  } catch(const std::exception & e) {std::cout<<Json{{"record","joint_rejection"},{"proof_schema","contact_exact_basis_v1"},{"cases",cases},{"queries",queries},{"reason",e.what()},{"H_s",0},{"adoptable",false}}.dump()<<'\n'<<std::flush;return 2;}
}
}
int main(int argc,char ** argv) {return run(argc,argv);}
