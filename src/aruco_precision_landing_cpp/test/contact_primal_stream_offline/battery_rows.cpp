// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// 同一重建状态机的只读observer，避免另写一套历史RHS算法。
#define main legacy_rebuild_main
#include "../contact_direction_support_offline/rebuild_rows.cpp"
#undef main

namespace
{
std::string byte_sha(const std::string & value)
{
  unsigned char hash[EVP_MAX_MD_SIZE];unsigned int size=0;
  std::unique_ptr<EVP_MD_CTX,decltype(&EVP_MD_CTX_free)> c(EVP_MD_CTX_new(),EVP_MD_CTX_free);
  require(c && EVP_DigestInit_ex(c.get(),EVP_sha256(),nullptr)==1 &&
    EVP_DigestUpdate(c.get(),value.data(),value.size())==1 &&
    EVP_DigestFinal_ex(c.get(),hash,&size)==1,"case hash failed");
  std::ostringstream out;for(unsigned int k=0;k<size;++k) {out<<std::hex<<std::setw(2)<<std::setfill('0')<<static_cast<int>(hash[k]);}return out.str();
}

/**
 * @brief 只读恢复后的完整物理行，提取固定冷初始化/193真实目标；不求LP或QR。
 * @param frames 原194因果帧。@param output 独占父收集器的case输出流。
 * @return 全部2182组、1088phase与15340方向核过后正常返回；旧重建输出另存。
 * @throws runtime_error 原行/计数/方向不符；保留已输出前缀，不改原证据。
 */
void battery(const Json & frames,std::ostream & output)
{
  int count=0,phases=0,queries=0;std::map<std::string,int> kinds;std::map<int,int> indices;
  std::set<std::pair<int,std::string>> precontract_seen;Observer observe;
  observe=[&](const std::string & stage,const Json & e,const n::Problem & p,
      const std::vector<f::Measurement> & history,const std::string & literal,std::size_t source_line) {
    const int frame=e.at("frame_id"),axis=e.at("axis");
    const bool bootstrap=stage=="bootstrap_base" || stage=="bootstrap_refined";
    const bool contraction=(stage=="cap_event" || stage=="product_support_event") && (frame==100 || frame==193);
    const bool current=stage=="current_query_proof" && (frame==100 || frame==193);
    if((bootstrap && frame!=100) || (!bootstrap && !contraction && !current)) {return;}
    const std::string kind=bootstrap?stage:contraction?"precontract_"+std::to_string(frame):"state_"+std::to_string(frame);
    Json spec=e.at("spec");if(stage=="bootstrap_refined") {spec["amplitude"]=e.at("cap");}
    const auto s=specification(spec,axis);const int leaf=bootstrap?e.at("id").get<int>():e.at("leaf").get<int>();
    const Json context_key={e.at("episode"),axis,e.at("axis_generation"),leaf};Json candidate=nullptr;
    if(current && s.harmonic && !precontract_seen.count({frame,context_key.dump()})) {
      // 无收缩事件时原四次内部查询仍执行，且未改RHS；从同一完整当前版本恢复这些q。
      auto pending=e;pending["inferred_unpublished_contract"]=true;pending["supports"]=Json::array();
      for(int j=0;j<2;++j) {for(int sign:{-1,1}) {std::vector<double> q(p.columns);q[j+2]=sign;pending["supports"].push_back({{"q",q}});}}
      observe("cap_event",pending,p,history,literal,source_line);
    }
    if(contraction) {require(precontract_seen.emplace(frame,context_key.dump()).second,"duplicate precontract snapshot");}
    if(bootstrap) {
      Json coordinates=spec;coordinates.erase("amplitude");std::vector<int> rows;std::vector<double> targets;
      const int prior=s.harmonic?12:0;
      for(std::size_t k=0;k<history.size();++k) {rows.push_back(prior+2*k);targets.push_back(history[k].value-s.offset);}
      candidate={{"node",context_key},{"coordinates_sha256",byte_sha(coordinates.dump())},{"observation_rows",rows},{"targets",targets}};++phases;
    }
    Json objectives=Json::array();
    const auto add=[&](const std::vector<double> & q,const std::string & family,int derivative,int sign,double tau,double pad) {
      objectives.push_back({{"id",objectives.size()},{"q",q},{"context",{{"kind",family},{"derivative",derivative},{"sign",sign},{"tau",tau}}},{"pad",pad}});
    };
    if(stage=="bootstrap_base") {
      for(const auto & q:e.at("coefficients")) {add(q.at("q").get<std::vector<double>>(),"coefficient",-1,0,0.,0.);}
    } else if(contraction) {
      require(e.at("supports").size()==4 && s.harmonic,"contraction four-query identity");
      for(const auto & q:e.at("supports")) {add(q.at("q").get<std::vector<double>>(),"coefficient",-1,0,0.,0.);}
    } else if(current) {
      require(e.at("supports").size()==6,"current six-query identity");
      const double origin=e.at("query_time");
      for(int sign:{1,-1}) {
        const auto existing=[&](int derivative) {
          const Json * match=nullptr;
          for(const auto & q:e.at("supports")) {if(q.at("derivative")==derivative && q.at("sign")==sign) {require(!match,"duplicate current direction");match=&q;}}
          require(match,"missing current direction");add(match->at("q").get<std::vector<double>>(),"current",derivative,sign,0.,match->at("pad"));
        };
        existing(0);
        for(double tau:{.13,.135,.14,.145,.15,.155,.16}) {
          const auto d=f::basis_direction(s,j::Interval(origin)+j::Interval(tau)-j::Interval(s.reference),0);auto q=d.q;for(auto & v:q) {v*=sign;}
          add(q,"future",0,sign,tau,(j::Interval(d.pad)+j::Interval(2e-10)).hi);
        }
        existing(1);existing(2);
      }
    }
    require(objectives.size()==(current?20u:contraction?4u:stage=="bootstrap_base" && s.harmonic?4u:0u),"objective count differs");
    Json out={{"record","joint_case"},{"id",count++},{"kind",kind},{"key",context_key},{"frame_id",frame},
      {"samples",history.size()},{"rhs_revision",bootstrap?0:e.at("rhs_revision").get<int>()},{"row_count",p.b.size()},
      {"origin",e.at("observed_clock")},{"current_time",history.back().time},{"model_reference",s.reference},{"spec",spec},{"candidate",candidate},{"matrix_sha256",matrix_sha(p)},
      {"problem",{{"columns",p.columns},{"a",p.a},{"b",p.b}}},{"queries",objectives},
      {"provenance",{{"source_line",source_line},{"source_literal_sha256",byte_sha(literal)},{"source_stage",stage},
        {"source_record",e.at("record")},{"inferred_unpublished_contract",e.value("inferred_unpublished_contract",false)},
        {"source_path","build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz"}}}};
    if(current) {out["model_index"]=indices[frame]++;}
    ++kinds[kind];queries+=objectives.size();output<<out.dump()<<'\n';require(static_cast<bool>(output),"case output failed");
  };
  rebuild(frames,observe);
  require(count==2182 && phases==1088 && queries==15340,"fixed joint battery incomplete");
  require(indices[100]==275 && indices[193]==275 && kinds["bootstrap_base"]==544 && kinds["bootstrap_refined"]==544 &&
    kinds["precontract_100"]==272 && kinds["precontract_193"]==272,"fixed battery stages differ");
  output<<Json{{"record","battery_preparation_summary"},{"cases",count},{"phase_cases",phases},{"queries",queries},{"kinds",kinds},
    {"no_LP_or_QR_executed",true},{"H_s",0},{"source_gate_pass",false},{"full_offline_goal_pass",false}}.dump()<<'\n'<<std::flush;
}
}

int main(int argc,char ** argv)
{
  auto * original=std::cout.rdbuf();std::ostream cases(original);
  try {
    require(argc==2,"usage: battery_rows FRAMES_JSON < ORIGINAL_CAPTURE_JSONL");std::ifstream file(argv[1]);require(static_cast<bool>(file),"frames unavailable");Json frames;file>>frames;
    // 原默认模型输出仍真实写入stderr供回归核对；case经独立stdout收集，不丢旧摘要。
    std::cout.rdbuf(std::cerr.rdbuf());battery(frames,cases);std::cout.rdbuf(original);return 0;
  } catch(const std::exception & e) {std::cout.rdbuf(original);std::cerr<<Json{{"record","battery_exception"},{"reason",e.what()}}.dump()<<'\n';return 1;}
}
