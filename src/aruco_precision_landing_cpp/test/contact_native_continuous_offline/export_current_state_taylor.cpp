// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "current_state_taylor.hpp"
#include <iomanip>
#include <iostream>
namespace n=aruco_precision_landing_cpp::native_continuous_offline;
using I=n::Interval;
/** @brief 导出独立有理区间核验输入/输出；18列全为可往返binary64，无GT或源注册。 */
int main()
{
  try {
    std::cout<<std::setprecision(17);int id=0;
    const std::array<I,8> cells{I(0.),I(0.,.005),I(.015,.12),I(-.2,.3),I(1.,2.),I(-2.,-1.),
      I(1009.65)+I(0.,.005)-I(1009.65),I(1010.65)+I(0.,1.)-I(1009.65)};
    for(int k=0;k<12;++k) {
      const std::array<double,3> center{1.25+k*.125,-.125+k*.01,.03125-k*.002};n::CurrentStateTaylor::Bounds bounds;
      for(int d=0;d<3;++d) {const double radius=k*.0005*(d+1);bounds[d]={center[d]-radius,center[d]+radius};}
      const double J=k%3==0?0.:k*.02;const n::CurrentStateTaylor state(bounds,J);
      for(I h:cells) {for(int d=0;d<3;++d) {
          const I value=n::quadratic_reference(state.mean_pva(),d,h),error=state.error(d,h);
          std::cout<<id++<<' '<<d<<' '<<J<<' '<<h.lo<<' '<<h.hi;
          for(const auto & b:bounds) {std::cout<<' '<<b[0]<<' '<<b[1];}
          for(double v:state.mean_pva()) {std::cout<<' '<<v;}
          std::cout<<' '<<value.lo<<' '<<value.hi<<' '<<error.lo<<' '<<error.hi<<'\n';
      }}
    }
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 1;}
}
