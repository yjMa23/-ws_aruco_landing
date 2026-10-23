// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "query_slot.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <iostream>
namespace q=aruco_precision_landing_cpp::query_slot_offline;
namespace n=aruco_precision_landing_cpp::native_support_offline;
using Json=nlohmann::json;
/**
 * @brief 导出确定性二维同A单调批次和每次实际行/支持证书，供独立有理顶点枚举。
 * @return 成功0，输入之外的数值/分配异常1；无GT、实际控制或运行时注册副作用。
 */
int main()
{
  try {
    n::Problem p;p.columns=2;
    for(int k=0;k<12;++k) {const double a=2.*std::acos(-1.)*k/12.;p.a.push_back(std::cos(a));p.a.push_back(std::sin(a));p.b.push_back(.8);}
    q::Support solver(p);int id=0;
    for(int revision=0;revision<=80;++revision) {
      Json append=nullptr,updates=Json::array();
      if(revision==20 || revision==40) {
        n::Problem added{2,revision==20?std::vector<double>{1.,1.}:std::vector<double>{-1.,2.},{revision==20?1.2:1.9}};
        solver.append(added);append={{"a",added.a},{"b",added.b}};
      }
      if(revision) {
        const int i=revision%solver.problem().b.size();const double upper=solver.problem().b[i]*.97;
        solver.tighten_bounds({i},{upper});updates.push_back({{"row",i},{"upper",upper}});
      }
      for(int j=0;j<3;++j) {
        const double angle=.37*revision+.13*j;std::vector<double> direction{std::cos(angle),std::sin(angle)};
        if(revision==55 && j==2) {direction={0.,0.};}
        const int slot=j==0?0:j==1?21:revision%22;const auto result=solver.support(slot,direction);const auto & c=result.certificate;const auto & f=result.fallback;Json backend=nullptr;
        if(f.backend_attempted) {const auto & b=f.backend;backend={{"valid",b.valid},{"status",b.status},{"bound",b.valid?Json(b.certified_bound):Json(nullptr)},{"dual",b.dual},{"primal",b.primal}};}
        const auto & original=solver.problem();const auto & augmented=solver.augmented_problem();
        std::cout<<Json{{"id",id++},{"revision",revision},{"local",j},{"append",j==0?append:Json(nullptr)},{"updates",j==0?updates:Json::array()},
          {"a",original.a},{"b",original.b},{"augmented_a",augmented.a},{"augmented_b",augmented.b},{"initial_rows",12},{"slot",slot},{"q",direction},
          {"bound",result.upper},{"sparse_bound",c.bound},{"rows",std::vector<int>(c.rows.begin(),c.rows.begin()+c.size)},{"weights",std::vector<double>(c.weights.begin(),c.weights.begin()+c.size)},
          {"cached",result.cached},{"new_rows_checked",result.new_rows_checked},{"pivots",f.pivots},{"backend_attempted",f.backend_attempted},{"used_backend",f.used_backend},{"backend",backend}}.dump()<<'\n';
      }
    }
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
