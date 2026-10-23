// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

#ifndef COST_ENABLED
#define COST_ENABLED 0
#endif
static_assert(COST_ENABLED==0 || COST_ENABLED==1,"COST_ENABLED must be0 or1");

namespace contact_cost
{
using Json=nlohmann::json;
using Clock=std::chrono::steady_clock;
inline std::int64_t now()
{return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();}
struct Count {const char * name;std::uint64_t value{0};};
struct Metric {const char * name;std::uint64_t calls{0};double seconds{0.};};
struct Node
{
  const char * name;int parent{-1},first{-1},next{-1};
  std::int64_t inclusive{0},children{0};std::uint64_t calls{0};
  std::vector<Count> counters;std::vector<Metric> metrics;
};
struct Sample
{
  int id{-1},episode{-1},tick{-1},current{0};double origin{0.};
  bool ready{false},initialization{false},complete{false};
  std::int64_t start{0},whole{0};std::vector<Node> nodes;
};
struct Ledger
{
  std::vector<Sample> frames;Sample * active{nullptr};Json summary=nullptr;
  Ledger() {frames.reserve(251);}
};
inline Ledger & ledger() {static Ledger value;return value;}

/** @brief 将同一父节点下的嵌套作用域累计到整数纳秒侧账。
 * @param name 静态字面名称；首次查找/分配的开销保留在父项剩余中。
 * @note 子项只计入直属父项，不参与数值计算；关闭版本不读取时钟。
 */
class Scope
{
#if COST_ENABLED
  Sample * sample_{nullptr};int node_{-1},parent_{-1};std::int64_t start_{0};
#endif
public:
  explicit Scope(const char * name)
  {
#if COST_ENABLED
    sample_=ledger().active;if(!sample_) {return;}
    parent_=sample_->current;
    for(int i=sample_->nodes[parent_].first;i>=0;i=sample_->nodes[i].next) {
      if(std::strcmp(sample_->nodes[i].name,name)==0) {node_=i;break;}
    }
    if(node_<0) {
      node_=sample_->nodes.size();Node value;value.name=name;value.parent=parent_;
      value.next=sample_->nodes[parent_].first;sample_->nodes.push_back(std::move(value));
      sample_->nodes[parent_].first=node_;
    }
    ++sample_->nodes[node_].calls;sample_->current=node_;start_=now();
#else
    (void)name;
#endif
  }
  Scope(const Scope &)=delete;Scope & operator=(const Scope &)=delete;
  ~Scope() noexcept
  {
#if COST_ENABLED
    if(!sample_) {return;}const auto duration=now()-start_;
    sample_->nodes[node_].inclusive+=duration;sample_->nodes[parent_].children+=duration;
    sample_->current=parent_;
#endif
  }
};
inline void count(const char * name,std::uint64_t value=1)
{
#if COST_ENABLED
  auto * sample=ledger().active;if(!sample) {return;}auto & values=sample->nodes[sample->current].counters;
  for(auto & item:values) {if(std::strcmp(item.name,name)==0) {item.value+=value;return;}}
  values.push_back({name,value});
#else
  (void)name;(void)value;
#endif
}
inline void metric(const char * name,double seconds)
{
#if COST_ENABLED
  auto * sample=ledger().active;if(!sample) {return;}auto & values=sample->nodes[sample->current].metrics;
  for(auto & item:values) {if(std::strcmp(item.name,name)==0) {++item.calls;item.seconds+=seconds;return;}}
  values.push_back({name,1,seconds});
#else
  (void)name;(void)seconds;
#endif
}

/** @brief 保留从getline后至原frame_timing自身flush结束的完整帧侧账。
 * @details 开关两版均保留根wall与身份；异常展开保留未完成帧。
 * 侧账只在EOF后另写，不插入原wire或改变proof节奏。
 */
class Frame
{
  Sample * sample_;
public:
  explicit Frame(int ordinal)
  {
    auto & data=ledger();if(data.active || data.frames.size()>=251) {throw std::runtime_error("invalid cost frame nesting/count");}
    const auto start=now();data.frames.emplace_back();sample_=&data.frames.back();sample_->start=start;
    sample_->id=ordinal;sample_->nodes.reserve(COST_ENABLED?256:1);Node root;root.name="frame";root.calls=1;
    sample_->nodes.push_back(std::move(root));data.active=sample_;
  }
  void identify(int id,int episode,int tick,double origin)
  {sample_->id=id;sample_->episode=episode;sample_->tick=tick;sample_->origin=origin;}
  void finish(bool ready,bool initialization,bool complete=true) noexcept
  {
    if(!sample_) {return;}sample_->whole=now()-sample_->start;sample_->ready=ready;
    sample_->initialization=initialization;sample_->complete=complete && sample_->current==0;sample_->nodes[0].inclusive=sample_->whole;
    ledger().active=nullptr;sample_=nullptr;
  }
  Frame(const Frame &)=delete;Frame & operator=(const Frame &)=delete;
  ~Frame() noexcept {finish(false,false,false);}
};

inline void write_all(int fd,const std::string & data)
{
  std::size_t done=0;
  while(done<data.size()) {const auto n=::write(fd,data.data()+done,data.size()-done);
    if(n<0 && errno==EINTR) {continue;}if(n<=0) {throw std::runtime_error("cost sidecar write failure");}done+=n;}
}
/** @brief EOF后独占创建侧账及单独I/O收据，完整写入并fsync。
 * @param complete 只有固定251 EOF与原summary输出成功后才为true。
 * @throws runtime_error 路径缺失、会计错误、创建/写入/fsync/关闭失败。
 * @note 收据自身的输出开销由collector外层wall覆盖，避免递归自报耗时。
 */
inline void save(bool complete)
{
  const char * path=std::getenv("CONTACT_COST_PROFILE");
  if(!path || !*path) {throw std::runtime_error("CONTACT_COST_PROFILE required");}
  const auto begin=now();Json frames=Json::array();
  for(const auto & frame:ledger().frames) {
    if(frame.current!=0) {throw std::runtime_error("cost scopes still active at frame finish");}
    Json nodes=Json::array();
    for(std::size_t i=0;i<frame.nodes.size();++i) {
      const auto & node=frame.nodes[i];if(node.inclusive<node.children || node.children<0) {throw std::runtime_error("cost tree containment failure");}
      Json counters=Json::object(),metrics=Json::object();
      for(const auto & item:node.counters) {counters[item.name]=item.value;}
      for(const auto & item:node.metrics) {if(!std::isfinite(item.seconds) || item.seconds<0.) {throw std::runtime_error("invalid legacy timing");}metrics[item.name]={{"calls",item.calls},{"total_s",item.seconds},{"label","nested_legacy_not_additive"}};}
      nodes.push_back({{"id",i},{"parent",node.parent},{"name",node.name},{"calls",node.calls},
        {"inclusive_ns",node.inclusive},{"children_ns",node.children},{"exclusive_ns",node.inclusive-node.children},
        {"counters",counters},{"legacy_metrics",metrics}});
    }
    frames.push_back({{"id",frame.id},{"episode",frame.episode},{"tick",frame.tick},{"origin",frame.origin},
      {"ready",frame.ready},{"includes_initialization",frame.initialization},{"complete",frame.complete},
      {"whole_ns",frame.whole},{"nodes",nodes}});
  }
  const Json out={{"schema","contact_cost_tree_v1"},{"enabled",static_cast<bool>(COST_ENABLED)},{"complete",complete},
    {"frames",frames},{"summary",ledger().summary},{"H_s",0},{"source_gate_pass",false},{"full_offline_goal_pass",false}};
  const std::string data=out.dump()+"\n";const auto encoded=now();
  int fd=::open(path,O_WRONLY|O_CREAT|O_EXCL,0600);if(fd<0) {throw std::runtime_error("cost sidecar exclusive open failure");}
  const auto opened=now();
  try {
    write_all(fd,data);const auto written=now();if(::fsync(fd)!=0) {throw std::runtime_error("cost sidecar fsync failure");}
    const auto synced=now();if(::close(fd)!=0) {fd=-1;throw std::runtime_error("cost sidecar close failure");}fd=-1;
    const auto closed=now();
    const Json receipt={{"schema","contact_cost_io_v1"},{"profile_bytes",data.size()},{"encode_ns",encoded-begin},
      {"open_ns",opened-encoded},{"write_ns",written-opened},{"fsync_ns",synced-written},{"close_ns",closed-synced},
      {"through_profile_close_ns",closed-begin},{"receipt_own_output_in_external_wall_only",true}};
    const int receipt_fd=::open((std::string(path)+".io.json").c_str(),O_WRONLY|O_CREAT|O_EXCL,0600);
    if(receipt_fd<0) {throw std::runtime_error("cost IO receipt exclusive open failure");}
    try {write_all(receipt_fd,receipt.dump()+"\n");if(::fsync(receipt_fd)!=0) {throw std::runtime_error("cost IO receipt fsync failure");}}
    catch(...) {::close(receipt_fd);throw;}
    if(::close(receipt_fd)!=0) {throw std::runtime_error("cost IO receipt close failure");}
  }catch(...) {if(fd>=0) {::close(fd);}throw;}
}
}

#define COST_JOIN_INNER(a,b) a##b
#define COST_JOIN(a,b) COST_JOIN_INNER(a,b)
#if COST_ENABLED
#define COST_SCOPE(name) ::contact_cost::Scope COST_JOIN(cost_scope_,__LINE__)(name)
#else
#define COST_SCOPE(name) ((void)0)
#endif
