// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_reoptimized_support_offline/reoptimized_support.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace s=aruco_precision_landing_cpp::reoptimized_support_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
using Json=nlohmann::json;
using Clock=std::chrono::steady_clock;

namespace
{
void require(bool condition,const std::string & message)
{if(!condition) {throw std::invalid_argument(message);}}
double elapsed(Clock::time_point started)
{return std::chrono::duration<double>(Clock::now()-started).count();}
bool nonnegative(const std::vector<double> & dual)
{return std::all_of(dual.begin(),dual.end(),[](double value) {return std::isfinite(value) && value>=0.;});}

/**
 * @brief 将末尾box布局的完整dual置换为原初始行后插入box的审计布局。
 * @param dual 原m个物理行和末尾2n个box乘子；不截负、不改变任何权重。
 * @param m 物理行数，n为1..7维，initial为原稳定box插入位置。
 * @return 与完整审计矩阵同序的m+2n维dual；错形状/索引抛invalid_argument。
 */
std::vector<double> stable_dual(const std::vector<double> & dual,int m,int n,int initial)
{
  require(n>=1 && n<=7 && m>=0 && m<=2048 && initial>=0 && initial<=m &&
    dual.size()==static_cast<std::size_t>(m+2*n),"invalid stable-box mapping");
  std::vector<double> out;out.reserve(dual.size());
  out.insert(out.end(),dual.begin(),dual.begin()+initial);
  out.insert(out.end(),dual.begin()+m,dual.end());
  out.insert(out.end(),dual.begin()+initial,dual.begin()+m);return out;
}
bool admitted(const s::Result & r,const std::vector<double> & dual)
{
  if(r.clipped!=0 || !std::isfinite(r.final_bound) || !nonnegative(dual)) {return false;}
  if(r.used_backend && (!r.backend_attempted || !r.backend.valid || r.backend.status!=0 || !nonnegative(r.backend.dual))) {return false;}
  return true;
}
const char * stop_name(s::Stop stop)
{
  switch(stop) {
    case s::Stop::kZero:return "ZERO";
    case s::Stop::kNumericOptimum:return "NUMERIC_OPTIMUM";
    case s::Stop::kBudget:return "BUDGET";
    case s::Stop::kCycle:return "CYCLE";
    case s::Stop::kNumerical:return "NUMERICAL";
  }return "UNKNOWN";
}
Json backend_json(const n::Result & r)
{
  return {{"valid",r.valid},{"status",r.status},{"iterations",r.iterations},{"primal",r.primal},
    {"dual",r.dual},{"certified_bound",r.valid?Json(r.certified_bound):Json(nullptr)},
    {"raw_dual_nonnegative",nonnegative(r.dual)},{"prepare_s",r.prepare_s},{"solve_s",r.solve_s},
    {"certify_s",r.certify_s},{"total_s",r.total_s}};
}

/**
 * @brief 每个真实目标只执行一次原double Session(p,{})支持，保留证书及全部失败。
 * @details 输入JSONL沿用problem/q/initial_rows/box_rows；原problem没有显式审计box。
 * dual采用原物理行+末尾box布局，audit_dual给原稳定box布局；二者仅置换。
 * @note 不调用precise、不加seed、不调整原算法；clipped非0或选中无效backend拒绝。
 */
void solve()
{
  std::string line;while(std::getline(std::cin,line)) {
    const auto started=Clock::now();const auto request=Json::parse(line);const auto & p=request.at("problem");
    const n::Problem problem{p.at("columns"),p.at("a").get<std::vector<double>>(),p.at("b").get<std::vector<double>>()};
    const auto q=request.at("q").get<std::vector<double>>();const int columns=problem.columns,rows=problem.b.size();
    const int initial=request.at("initial_rows");
    require(initial>=0 && initial<=rows && request.at("box_rows")==2*columns,"invalid requested stable box");
    const auto construct=Clock::now();s::Session session(problem,{});const double construct_s=elapsed(construct);
    const auto r=session.support(q);
    std::vector<double> dual(rows+2*columns);std::string source;
    std::vector<int> selected_rows;std::vector<double> selected_weights;
    bool shape=true;
    if(r.certificate.size>=0 && r.certificate.size<=columns) {for(int k=0;k<r.certificate.size;++k) {
        selected_rows.push_back(r.certificate.rows[k]);selected_weights.push_back(r.certificate.weights[k]);
    }}
    if(r.used_backend) {
      source="NATIVE_BACKEND";shape=r.backend.dual.size()==static_cast<std::size_t>(rows);
      if(shape) {std::copy(r.backend.dual.begin(),r.backend.dual.end(),dual.begin());}
    } else {
      source=r.certificate.size?"SPARSE_BASIS":"UNITBOX_RESIDUAL";
      shape=r.certificate.size>=0 && r.certificate.size<=columns;std::set<int> unique;
      if(shape) {for(int k=0;k<r.certificate.size;++k) {
          const int row=r.certificate.rows[k];const double weight=r.certificate.weights[k];
          if(row<0 || row>=rows+2*columns || !unique.insert(row).second) {shape=false;continue;}
          dual[row]=weight;
      }}
    }
    const auto audit=stable_dual(dual,rows,columns,initial);
    const bool valid=shape && admitted(r,dual);
    std::size_t negative=0;for(double value:dual) {negative+=value<0.;}
    Json backend=nullptr;if(r.backend_attempted) {backend=backend_json(r.backend);}
    const auto & primal=r.used_backend?r.backend.primal:r.primal;
    Json result={{"valid",valid},{"status",valid?0:-1},{"status_domain","CERTIFICATE_ADMISSION"},
      {"source",source},{"stop",static_cast<int>(r.stop)},{"stop_name",stop_name(r.stop)},
      {"iterations",r.pivots},{"pivots",r.pivots},{"initial",r.initial},{"clipped",r.clipped},
      {"primal",primal},{"basis_primal",r.primal},{"warm_rows",session.warm_rows()},
      {"max_violation",r.max_violation},{"dual",dual},{"audit_dual",audit},{"dual_layout","original_then_box"},
      {"raw_dual_nonnegative",nonnegative(dual)},{"negative_dual_count",negative},
      {"bound",valid?Json(r.final_bound):Json(nullptr)},{"certified_bound",valid?Json(r.final_bound):Json(nullptr)},
      {"raw_final_bound",r.final_bound},{"sparse_certificate",{{"size",r.certificate.size},{"rows",selected_rows},{"weights",selected_weights},{"bound",r.certificate.bound}}},
      {"backend_attempted",r.backend_attempted},{"used_backend",r.used_backend},{"backend",backend},
      {"prepare_s",construct_s},{"solve_s",r.total_s},{"certify_s",r.certify_s},{"cache_s",r.cache_s},
      {"basis_s",r.basis_s},{"scan_s",r.scan_s},{"pivot_s",r.pivot_s},{"support_total_s",r.total_s},
      {"backend_whole_s",r.backend_whole_s},{"total_s",elapsed(started)}};
    std::cout<<Json{{"input",request},{"result",result}}.dump()<<'\n';std::cout.flush();
  }
}
void self_test()
{
  require(stable_dual({0.,1.,2.,3.,4.,5.,6.},3,2,1)==std::vector<double>({0.,3.,4.,5.,6.,1.,2.}),"stable mapping differs");
  for(int initial:{-1,4}) {bool threw=false;try {stable_dual(std::vector<double>(7),3,2,initial);} catch(const std::invalid_argument &) {threw=true;}require(threw,"invalid mapping admitted");}
  s::Result r;r.final_bound=1.;r.clipped=0;require(admitted(r,{0.,1.}),"nonnegative sparse certificate rejected");
  require(!admitted(r,{-std::numeric_limits<double>::denorm_min()}),"negative sparse weight admitted");
  require(!admitted(r,{std::numeric_limits<double>::quiet_NaN()}),"nonfinite sparse weight admitted");
  r.clipped=1;require(!admitted(r,{1.}),"clipped candidate admitted");r.clipped=0;
  r.used_backend=true;r.backend_attempted=true;r.backend.valid=false;require(!admitted(r,{1.}),"invalid selected backend admitted");
  r.backend.valid=true;r.backend.status=0;r.backend.dual={-1.};require(!admitted(r,{1.}),"negative selected backend admitted");
  r.backend.dual={1.};require(admitted(r,{1.}),"valid selected backend rejected");
  std::cout<<Json{{"checks",10},{"pass",true}}.dump()<<'\n';
}
}
int main(int argc,char ** argv)
{
  try {
    if(argc==2 && std::string(argv[1])=="--solve") {solve();}
    else if(argc==2 && std::string(argv[1])=="--self-test") {self_test();}
    else {throw std::invalid_argument("usage: basis_solve --solve < REQUEST_JSONL | --self-test");}
    require(static_cast<bool>(std::cout),"output stream failed");
  } catch(const std::exception & e) {std::cerr<<Json{{"record","exception"},{"message",e.what()}}.dump()<<'\n';return 1;}
  return 0;
}
