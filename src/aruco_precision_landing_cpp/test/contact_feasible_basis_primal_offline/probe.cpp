// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_persistent_forest_offline/persistent_axis.hpp"
#include "../contact_prediction_journal_offline/journal.hpp"
#include <cfenv>
#include <fstream>
#include <iostream>
#include <xmmintrin.h>
namespace a=aruco_precision_landing_cpp;
namespace f=a::incremental_halfspace_offline;
using Json=nlohmann::json;
using Clock=std::chrono::steady_clock;
using I=a::joint_strip_offline::Interval;
/** @brief 输出原行稀疏/完整后端证书及回退分支；无控制资格，保留失败值。 */
Json record(const a::query_slot_offline::Result & r,const std::vector<double> & q)
{
  const auto & c=r.certificate;const auto & b=r.fallback;
  Json out={{"q",q},{"bound",r.upper},{"sparse_bound",c.bound},{"rows",std::vector<int>(c.rows.begin(),c.rows.begin()+c.size)},
    {"weights",std::vector<double>(c.weights.begin(),c.weights.begin()+c.size)},{"cached",r.cached},{"used_fallback",r.used_fallback},
    {"backend_attempted",b.backend_attempted},{"used_backend",b.used_backend},{"backend_basis_prepared",r.backend_basis_prepared},
    {"transfer_checked",r.transfer_checked},{"transferred",r.transferred},{"transfer_check_s",r.transfer_check_s},{"total_s",r.total_s},
    {"backend",nullptr},{"fallback",nullptr}};
  if(r.used_fallback) {out["fallback"]={{"initial",b.initial},{"stop",static_cast<int>(b.stop)},{"pivots",b.pivots},{"clipped",b.clipped},{"total_s",b.total_s}};}
  if(b.backend_attempted) {const auto & x=b.backend;out["backend"]={{"valid",x.valid},{"status",x.status},{"iterations",x.iterations},
      {"bound",x.valid?Json(x.certified_bound):Json(nullptr)},{"primal",x.primal},{"dual",x.dual},{"prepare_s",x.prepare_s},{"solve_s",x.solve_s},{"certify_s",x.certify_s},{"total_s",x.total_s}};}
  return out;
}
/**
 * @brief 同一原193最终P上冷槽固定查询；系数也用最终P，不冒充原因果cap前查询。
 * @param argv 原完整输入及模式0/1；不接受外部基、点、乘子、GT或可调预算。
 * @return 所有275/2738完成为0，输入/FP/1s看门狗/输出异常为1并保留前缀。
 * @note 完整内部钟含DOM/冷构造/全查询/证书编码及输出flush；父另计fsync/退出。
 */
int main(int argc,char ** argv)
{
  const auto start=Clock::now();a::prediction_journal_offline::Writer writer(std::cout,true);
  try {
    if(argc!=3 || (std::string(argv[2])!="0"&&std::string(argv[2])!="1")) {throw std::invalid_argument("fixed input and mode0/1");}
    if(std::fegetround()!=FE_TONEAREST||(_mm_getcsr()&0xe040)) {throw std::runtime_error("original FP environment required");}
    const bool transfer=std::string(argv[2])=="1";std::ifstream file(argv[1]);Json input;file>>input;
    if(input.at("origin")!=1009.65||input.at("axes").size()!=6) {throw std::invalid_argument("original193 required");}
    int models=0,queries=0,native=0,checked=0,transferred=0;bool failed=false;
    for(int axis=0;axis<6;++axis) {const auto & data=input.at("axes").at(axis);
      for(const auto & m:data.at("models")) {
        if(m.at("axis")!=axis||m.at("observed")!=1009.65||m.at("samples")!=171) {throw std::invalid_argument("fixed current model");}
        const auto & j=m.at("spec"),&p=m.at("problem");f::Specification s;s.channel=axis;s.first=j.at("first");s.reference=j.at("reference");s.offset=j.at("offset");s.amplitude=j.at("amplitude");s.frequency=j.at("frequency");s.radius=j.at("radius");s.harmonic=j.at("harmonic");s.product_factor=j.at("product_factor");s.scale=j.at("scale").get<std::vector<double>>();
        a::query_slot_offline::Support support({p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()});++models;
        const auto query=[&](int slot,const std::vector<double> & q,const char * kind) {
            if(Clock::now()-start>std::chrono::seconds(1)) {throw std::runtime_error("original1s watchdog");}
            const auto r=support.support(slot,q,transfer);++queries;native+=r.fallback.backend_attempted;checked+=r.transfer_checked;transferred+=r.transferred;
            failed|=r.fallback.backend_attempted&&!r.fallback.backend.valid;
            auto out=record(r,q);out.update({{"record","query"},{"id",queries-1},{"model",models-1},{"axis",axis},{"leaf",m.at("id")},{"revision",m.at("revision")},{"slot",slot},{"kind",kind}});writer.write(std::move(out));
          };
        if(s.harmonic) {for(int k=0;k<2;++k) {for(int sign=0;sign<2;++sign) {std::vector<double> q(s.scale.size());q[2+k]=sign?1.:-1.;query(18+2*k+sign,q,"coefficient_final_P");}}}
        for(int d=0;d<3;++d) {const auto direction=f::basis_direction(s,I(1009.65)-I(s.reference),d);
          for(int sign=0;sign<2;++sign) {auto q=direction.q;for(auto & v:q) {v*=sign?1.:-1.;}query(6*d+sign,q,"current");}}
      }
    }
    if(models!=275||queries!=2738) {throw std::runtime_error("complete275/2738 required");}
    writer.write({{"record","summary"},{"models",models},{"queries",queries},{"native",native},{"transfer_checked",checked},{"transferred",transferred},
      {"mode",transfer},{"numeric_backend_failure",failed},{"source_gate_pass",false},{"full_offline_goal_pass",false}},true);
    std::cerr<<Json{{"complete_core_ms",std::chrono::duration<double,std::milli>(Clock::now()-start).count()},{"all_output_flush_included",true}}.dump()<<'\n';return failed?1:0;
  }catch(const std::exception & e) {writer.write({{"record","failure"},{"reason",e.what()},{"source_gate_pass",false}},true);std::cerr<<e.what()<<'\n';return 1;}
}
