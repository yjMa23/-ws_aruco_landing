// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "enclosure.hpp"
#include "../contact_joint_dual_lift_offline/wire.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
#include <set>

using namespace aruco_precision_landing_cpp::union_enclosure_offline;
using Json=nlohmann::json;
using aruco_precision_landing_cpp::joint_dual_lift_offline::emit;
namespace
{
Json box_json(const Box & box) {Json a=Json::array();for(auto b:box) {a.push_back({b.lo,b.hi});}return a;}
Json contraction_json(const Contraction & c) {return { {"box",box_json(c.box)},{"lower",c.lower},{"upper",c.upper}};}
Interval interval(const Json & a) {return {a.at(0).get<double>(),a.at(1).get<double>()};}
double leaf_upper(const Leaf & leaf,const Query & q,const std::vector<double> & weights)
{
  const int n=leaf.model.problem.columns;const auto & p=leaf.model.problem;
  if(weights.size()!=p.b.size()+2*n) {throw std::runtime_error("LEAF_WEIGHT_SIZE");}
  Box residual;for(double a:q.q) {residual.emplace_back(a);}Interval rhs;
  for(std::size_t i=0;i<weights.size();++i) {const double w=weights[i];if(!std::isfinite(w)||w<0.) {throw std::runtime_error("NEGATIVE_WEIGHT");}
    if(w==0.) {continue;}rhs=rhs+Interval(w)*Interval(i<p.b.size()?p.b[i]:1.);
    for(int k=0;k<n;++k) {const double a=i<p.b.size()?p.a[i*n+k]:((i-p.b.size())/2==static_cast<std::size_t>(k)?((i-p.b.size())%2?-1.:1.):0.);
      residual[k]=residual[k]-Interval(w)*Interval(a);}}
  return (rhs+support(Box(n,Interval(-1.,1.)),residual)+q.constant).hi;
}
}
/**
 * @brief 单次回放：完整输入/包含/固定中分/全部证书与实际CBOR输出均计时。
 * 输入旧oracle只用于必要筛选，未调用LP且不代表实时源或控制资格；任何异常退出1。
 */
int main(int argc,char ** argv)
{
  const auto start=std::chrono::steady_clock::now();
  try {
    if(argc!=2) {throw std::runtime_error("INPUT_PATH_REQUIRED");}std::ifstream file(argv[1]);Json input;file>>input;
    std::vector<Model> models;for(const auto & a:input.at("models")) {
      Model m;m.id=a.at("id");m.axis=a.at("axis");m.revision=a.at("revision");m.problem.columns=a.at("problem").at("columns");
      m.problem.a=a.at("problem").at("a").get<std::vector<double>>();m.problem.b=a.at("problem").at("b").get<std::vector<double>>();
      m.q0=a.at("q0").get<std::vector<double>>();m.scale=a.at("scale").get<std::vector<double>>();m.shift=a.at("shift");
      const double angle=a.at("frequency").get<double>()*m.shift;m.cosine=std::cos(angle);m.sine=std::sin(angle);models.push_back(m);
    }
    Frame frame;frame.synchronize(input.at("generation"),input.at("observed"),input.at("now"),input.at("deadline"),models);
    for(const auto & leaf:frame.leaves()) {Json forward=Json::array(),inverse=Json::array();for(const auto & row:leaf.forward) {forward.push_back(box_json(row));}for(const auto & row:leaf.inverse) {inverse.push_back(box_json(row));}
      emit({{"record","leaf"},{"id",leaf.model.id},{"cosine",leaf.model.cosine},{"sine",leaf.model.sine},{"forward",forward},{"inverse",inverse},
        {"original",contraction_json(leaf.original)},{"projected",box_json(leaf.projected)},{"shifted",contraction_json(leaf.shifted)}});}
    for(const auto & node:frame.nodes()) {emit({{"record","node"},{"id",node.id},{"members",node.members},{"left",node.left},{"right",node.right},{"box",box_json(node.box)}});}
    std::size_t total_visits=0,total_obligations=0;bool tight=true;int group_id=0;
    for(const auto & group:input.at("groups")) {
      std::vector<Query> queries;std::map<int,Json> oracle;
      for(const auto & item:group.at("queries")) {Query q;q.leaf=item.at("leaf");q.revision=item.at("revision");q.q=item.at("q").get<std::vector<double>>();
        q.constant=interval(item.at("constant_interval"));queries.push_back(q);if(!oracle.emplace(q.leaf,item).second) {throw std::runtime_error("DUPLICATE_LEAF");}}
      std::map<int,const Query *> qmap;for(const auto & q:queries) {qmap.emplace(q.leaf,&q);}std::vector<int> roots;
      for(int id:frame.roots()) {if(frame.leaves()[frame.nodes()[id].members[0]].model.axis==group.at("axis").get<int>()) {roots.push_back(id);}}
      std::vector<int> visited;std::set<int> visited_set;double lower=-std::numeric_limits<double>::infinity();int lower_leaf=-1;
      std::map<int,double> original_upper;
      auto visit=[&](int leaf) {
          if(!visited_set.insert(leaf).second) {return;}const auto & a=oracle.at(leaf);visited.push_back(leaf);
          const double lo=interval(a.at("lower_interval")).lo;const double upper=leaf_upper(frame.leaves()[leaf],*qmap.at(leaf),a.at("dual").get<std::vector<double>>());
          if(lo>upper) {throw std::runtime_error("LOWER_EXCEEDS_UPPER");}original_upper.emplace(leaf,upper);if(lo>lower) {lower=lo;lower_leaf=leaf;}
          emit({{"record","visit"},{"group",group_id},{"leaf",leaf},{"lower",lo},{"upper",upper}});
        };
      for(int id:roots) {visit(frame.nodes()[id].members.front());}
      int certificate=0;std::map<int,int> certificate_for;std::map<int,double> active,pruned;
      auto evaluate=[&](int id) {
          const auto & node=frame.nodes()[id];if(node.members.size()==1&&visited_set.count(node.members[0])) {
            const int leaf=node.members[0];emit({{"record","bound"},{"group",group_id},{"certificate",certificate},{"node",id},{"kind","leaf"},{"source",leaf},{"upper",original_upper.at(leaf)}});
            certificate_for[id]=certificate++;return original_upper.at(leaf);
          }
          double best=std::numeric_limits<double>::infinity();int source=-1;Bound chosen;
          for(int leaf:visited) {if(frame.leaves()[leaf].rows.size()!=node.rows.size()||frame.leaves()[leaf].model.problem.columns!=static_cast<int>(node.box.size())) {continue;}
            auto b=frame.bound(id,queries,oracle.at(leaf).at("dual").get<std::vector<double>>(),input.at("now"));
            if(b.upper<best) {best=b.upper;source=leaf;chosen=std::move(b);}}
          if(source<0) {throw std::runtime_error("MISSING_CERTIFICATE");}Json rows=Json::array();const auto w=oracle.at(source).at("dual").get<std::vector<double>>();
          for(std::size_t i=0;i<w.size();++i) {if(w[i]!=0.) {rows.push_back({{"row",i},{"coefficients",box_json(node.rows[i])},{"rhs",node.rhs[i]}});}}
          emit({{"record","bound"},{"group",group_id},{"certificate",certificate},{"node",id},{"kind","block"},{"source",source},{"rows",rows},
            {"direction",box_json(chosen.direction)},{"residual",box_json(chosen.residual)},{"constant",chosen.constant},{"rhs",chosen.rhs},{"upper",chosen.upper}});
          certificate_for[id]=certificate++;return best;
        };
      for(int id:roots) {active[id]=evaluate(id);}
      while(!active.empty()) {
        auto best=active.begin();for(auto it=active.begin();it!=active.end();++it) {if(it->second>best->second) {best=it;}}
        const double tolerance=1e-7*std::max(1.,std::abs(lower));if(best->second-lower<=tolerance) {break;}
        const int id=best->first;active.erase(best);const double refreshed=evaluate(id);
        if(refreshed<lower) {pruned[id]=refreshed;continue;}
        const auto & node=frame.nodes()[id];if(node.left<0) {visit(node.members[0]);active[id]=evaluate(id);
          if(active[id]-lower>tolerance) {throw std::runtime_error("ORIGINAL_LEAF_NOT_TIGHT");}
        } else {for(int child:{node.left,node.right}) {if(frame.nodes()[child].left<0) {visit(frame.nodes()[child].members[0]);}
            const double u=evaluate(child);if(u<lower) {pruned[child]=u;}else {active[child]=u;}}}
      }
      Json frontier=Json::array();double upper=-std::numeric_limits<double>::infinity();
      for(const auto * set:{&active,&pruned}) {for(const auto & a:*set) {upper=std::max(upper,a.second);frontier.push_back({{"node",a.first},{"certificate",certificate_for.at(a.first)},{"pruned",set==&pruned}});}}
      const bool pass=upper-lower<=1e-7*std::max(1.,std::abs(lower));tight=tight&&pass;total_visits+=visited.size();total_obligations+=queries.size();
      emit({{"record","group"},{"id",group_id},{"axis",group.at("axis")},{"context",group.at("context")},{"visited",visited},{"frontier",frontier},
        {"lower_leaf",lower_leaf},{"lower",lower},{"upper",upper},{"tight",pass}});++group_id;
    }
    emit({{"record","summary"},{"models",models.size()},{"groups",group_id},{"visits",total_visits},{"obligations",total_obligations},
      {"tight",tight},{"pass_reduction",total_visits*5<=total_obligations},{"new_lp_calls",0},{"source_gate_pass",false},
      {"elapsed_before_summary_ms",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()}});
    return 0;
  } catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
