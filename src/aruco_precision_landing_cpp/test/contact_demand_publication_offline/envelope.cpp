// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "envelope.hpp"
#include "../contact_native_continuous_offline/current_state_taylor.hpp"
#include "../contact_persistent_forest_offline/continuous_snapshot.hpp"
#include <cfenv>
#include <set>
#include <xmmintrin.h>
namespace aruco_precision_landing_cpp::demand_publication_offline
{
namespace n=native_continuous_offline;
namespace
{
void need(bool ok) {if(!ok) {throw std::invalid_argument("DEMAND_ENVELOPE_INVALID");}}
void mode() {need(std::fegetround()==FE_TONEAREST&&(_mm_getcsr()&0xe040)==0);}
bool in_task(double origin,double right)
{const double sum=origin+right,z=sum-origin,error=(origin-(sum-z))+(right-z);return sum<1030.||(sum==1030.&&error<=0.);}
}
std::array<double,3> curvature(const p::c::Specification & s,std::array<double,2> frequency,const std::array<double,3> & mean)
{
  mode();for(double value:mean) {need(std::isfinite(value));}std::array<double,3> out{};out[0]=p::physical_curvature(s,frequency,mean[2]);
  if(s.harmonic) {const I w(std::max(std::abs(frequency[0]),std::abs(frequency[1])));out[1]=(I(s.amplitude)*w*w*w).hi;out[2]=(I(s.amplitude)*w*w*w*w).hi;}return out;
}
Json snapshot(const std::array<n::Cell,200> & cells,const Mean & mean,double origin)
{
  mode();need(std::isfinite(origin));for(const auto & axis:mean) {for(double x:axis) {need(std::isfinite(x));}}
  const double roll=n::quadratic_reference(mean[4],1,I(0.,1.)).magnitude(),pitch=n::quadratic_reference(mean[5],1,I(0.,1.)).magnitude();
  Json output=Json::array();double longest=0.,start=0.;bool running=false;std::size_t inside=0;
  for(int k=0;k<200;++k) {auto cell=cells[k];need(cell.left==static_cast<double>(k)/200.&&cell.right==static_cast<double>(k+1)/200.);n::state_error_balls(cell,roll,pitch);
    std::array<I,3> angles;for(int axis=0;axis<3;++axis) {angles[axis]=n::quadratic_reference(mean[axis+3],0,I(cell.left,cell.right))+I(-2e-10,2e-10);}
    const double budget=persistent_forest_offline::ideal_gap_budget(angles,cell);const bool task=in_task(origin,cell.right),good=task&&budget<.005;
    if(good) {++inside;if(!running) {running=true;start=cell.left;}longest=std::max(longest,(I(cell.right)-I(start)).lo);}else {running=false;}
    Json errors=Json::array();for(const auto & axis:cell.error) {Json values=Json::array();for(auto e:axis) {values.push_back({e.lo,e.hi});}errors.push_back(values);}
    output.push_back({{"start",cell.left},{"end",cell.right},{"axis_error",errors},{"balls",cell.balls},{"ideal_gap_budget_m",budget},{"ideal_cell_sufficient",good},{"inside_original_task",task}});
  }
  return {{"rate",{roll,pitch}},{"cells",output},{"ideal_inside_cells",inside},{"longest_ideal_run_s",longest},{"H_s",0},{"not_reachable_window",true}};
}
Json envelope(const std::vector<Leaf> & leaves,const Mean & mean,double origin)
{
  mode();need(!leaves.empty());std::array<int,6> counts{};std::set<int> ids;std::array<n::Cell,200> cells{};
  for(int k=0;k<200;++k) {cells[k].left=static_cast<double>(k)/200.;cells[k].right=static_cast<double>(k+1)/200.;}
  for(const auto & leaf:leaves) {need(leaf.id>=0&&leaf.axis>=0&&leaf.axis<6&&ids.insert(leaf.id).second&&std::isfinite(leaf.jerk)&&leaf.jerk>=0.);
    for(double M:leaf.curvature) {need(std::isfinite(M)&&M>=0.);}for(const auto & endpoint:leaf.upper) {for(const auto & d:endpoint) {for(double U:d) {need(std::isfinite(U));}need(-d[0]<=d[1]);}}
    std::array<I,3> initial,span;for(int d=0;d<3;++d) {need(-leaf.upper[0][d][0]<=leaf.upper[0][d][1]);initial[d]=I(-leaf.upper[0][d][0],leaf.upper[0][d][1]);std::array<double,2> upper;
      for(int side=0;side<2;++side) {upper[side]=p::c::maximum(leaf.upper[0][d][side],leaf.upper[1][d][side],leaf.curvature[d],I(.16));}need(-upper[0]<=upper[1]);span[d]=I(-upper[0],upper[1]);}
    for(int k=0;k<200;++k) {auto & cell=cells[k];const I h=I(origin)+I(cell.left,cell.right)-I(origin),radius(h.magnitude());
      for(int d=0;d<3;++d) {I value=initial[d];if(d==0) {value=value+h*initial[1]+joint_strip_offline::square(h)*initial[2]/I(2.);}else if(d==1) {value=value+h*initial[2];}
        I remainder=I(leaf.jerk)*radius;if(d<2) {remainder=remainder*radius/I(2.);}if(d==0) {remainder=remainder*radius/I(3.);}value=value+I(-remainder.hi,remainder.hi);
        // 两个外包覆盖同一叶、同一参考的真实物理曲线；交集不删除任何可行物理取值。
        if(k<32) {const double lo=std::max(value.lo,span[d].lo),hi=std::min(value.hi,span[d].hi);need(lo<=hi);value=I(lo,hi);}
        auto & target=cell.error[leaf.axis][d];target=counts[leaf.axis]==0?value:I(std::min(target.lo,value.lo),std::max(target.hi,value.hi));
      }
    }++counts[leaf.axis];
  }
  for(int count:counts) {need(count>0);}return snapshot(cells,mean,origin);
}
}
