// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "mean.hpp"
#include <algorithm>
#include <stdexcept>
namespace aruco_precision_landing_cpp::joint_proposal_witness_offline
{
namespace
{
void need(bool ok,const char * why) {if(!ok) {throw std::runtime_error(why);}}
void within(Clock::time_point deadline) {need(Clock::now()<deadline,"DEADLINE");}
}
Result certify_mean(const Problem & source,const Problem & target,
  const std::vector<std::vector<double>> & points,bool accepted,Clock::time_point deadline)
{
  const auto start=Clock::now();Result out;
  try {
    within(deadline);square_root_joint_support_offline::validate_problem(source);square_root_joint_support_offline::validate_problem(target);
    need(accepted,"ORIGINAL_QUERY_FAILURE");need(source.columns==target.columns,"COORDINATE_DIMENSION");
    const int n=target.columns;need(points.size()==static_cast<std::size_t>(n==7?4:2),"PROPOSAL_COUNT");out.point.assign(n,0.);
    for(const auto & point:points) {within(deadline);need(square_root_joint_support_offline::numeric_point(source,point),"SOURCE_POINT_UNAVAILABLE_OR_NUMERIC_INVALID");
      for(int k=0;k<n;++k) {out.point[k]+=point[k]/points.size();}}
    for(double x:out.point) {need(std::isfinite(x),"MEAN_NONFINITE");}
    auto record=[&](Interval r,int row) {if(out.maximum_row<0 || r.hi>out.maximum_residual.hi) {out.maximum_residual=r;out.maximum_row=row;}};
    for(std::size_t row=0;row<target.b.size();++row) {if(row%32==0) {within(deadline);}Interval value;bool first=true;
      // 零项、±1符号和退化相等等式精确处理，避免把单位盒贴边误判为正残差。
      for(int k=0;k<n;++k) {const double a=target.a[row*n+k];if(a==0.) {continue;}
        const Interval term=a==1.?Interval(out.point[k]):a==-1.?-Interval(out.point[k]):Interval(a)*Interval(out.point[k]);
        value=first?term:value+term;first=false;}
      record(value.lo==value.hi && value.lo==target.b[row]?Interval(0.):value-Interval(target.b[row]),row);
    }
    for(int k=0;k<n;++k) {record(out.point[k]==1.?Interval(0.):Interval(out.point[k])-Interval(1.),target.b.size()+2*k);
      record(out.point[k]==-1.?Interval(0.):-Interval(out.point[k])-Interval(1.),target.b.size()+2*k+1);}
    within(deadline);out.valid=out.maximum_residual.hi<=0.;out.reason=out.valid?"STRICT_CURRENT_P_MEAN":"CURRENT_P_NOT_CERTIFIED";
  }catch(const std::exception & e) {out.valid=false;out.reason=e.what();}
  out.total_s=std::chrono::duration<double>(Clock::now()-start).count();return out;
}
}
