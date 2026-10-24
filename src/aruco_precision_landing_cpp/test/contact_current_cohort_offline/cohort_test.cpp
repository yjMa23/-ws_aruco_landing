// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cohort.hpp"
#include <gtest/gtest.h>
#include <cfenv>
#include <limits>
using namespace aruco_precision_landing_cpp;
namespace c=current_cohort_offline;
namespace p=persistent_forest_offline;
namespace n=native_continuous_offline;
namespace
{
c::Json model()
{return {{"axis",0},{"revision",std::uint64_t(4)},{"observed",1009.65},{"spec",{{"first",1000.},{"reference",1000.},{"offset",2.},{"amplitude",0.},{"frequency",0.},{"radius",0.},{"product_factor",0.},{"harmonic",false},{"scale",{.01,8.}}}}};}
c::Json axes()
{c::Json out=c::Json::array();for(int j=0;j<6;++j) {out.push_back(c::axis({{{-.001,.001},{-.002,.002},{-.003,.003}}},.001,1005.));}return out;}
}
TEST(CurrentCohort,DirectionAndConstantKeepOriginalCoordinates)
{
  auto m=model();for(int d=0;d<3;++d) {auto minus=c::direction(m,0,1009.65,d,-1),plus=c::direction(m,0,1009.65,d,1);
    EXPECT_EQ(minus.revision,4u);ASSERT_EQ(plus.q.size(),2u);for(int k=0;k<2;++k) {EXPECT_EQ(minus.q[k],-plus.q[k]);}
    EXPECT_LE(plus.constant.lo-minus.constant.hi,d==0?4.:0.);EXPECT_GE(plus.constant.hi-minus.constant.lo,d==0?4.:0.);
    if(d==2) {EXPECT_EQ(plus.q,std::vector<double>({0.,0.}));}
  }
}
TEST(CurrentCohort,RejectsInvalidQueryIdentity)
{
  auto m=model();
  EXPECT_THROW(c::direction(m,0,1009.64,0,1),std::invalid_argument);
  EXPECT_THROW(c::direction(m,-1,1009.65,0,1),std::invalid_argument);
  EXPECT_THROW(c::direction(m,0,1009.65,3,1),std::invalid_argument);
  EXPECT_THROW(c::direction(m,0,1009.65,0,0),std::invalid_argument);
  m["spec"]["offset"]=true;
  EXPECT_THROW(c::direction(m,0,1009.65,0,1),std::invalid_argument);
  m=model();m["spec"]["scale"][0]=std::numeric_limits<double>::infinity();
  EXPECT_THROW(c::direction(m,0,1009.65,0,1),std::invalid_argument);
  m=model();m["spec"]["reference"]=1010.;
  EXPECT_THROW(c::direction(m,0,1009.65,0,1),std::invalid_argument);
}
TEST(CurrentCohort,HeldIdenticalIsBitIdenticalExceptExplicitLabelAndTiming)
{
  const n::Envelope e;const auto a=axes();auto old=p::continuous_snapshot(a,1005.07337,e,true),held=p::continuous_snapshot(a,1005.07337,e,true,a);
  old.erase("whole_s");held.erase("whole_s");held.erase("held_reference_comparison");EXPECT_EQ(old.dump(),held.dump());EXPECT_EQ(c::runs(old).size(),1u);
}
TEST(CurrentCohort,HeldTranslationCoversCoefficientsAcrossAllClosedCells)
{
  const n::Envelope e;const auto old=axes();auto a=old;
  a[0]=c::axis({{{.0002,.0004},{.002,.0022},{-.001,-.0008}}},.001,1005.);
  const auto out=p::continuous_snapshot(a,1005.07337,e,true,old);ASSERT_EQ(out["cells"].size(),200u);
  const n::CurrentStateTaylor state({{{.0002,.0004},{.002,.0022},{-.001,-.0008}}},.001);
  for(const auto & cell:out["cells"]) {for(int d=0;d<3;++d) {for(double h:{.07337+cell["start"].get<double>(),.07337+cell["end"].get<double>()}) {
    const auto value=n::quadratic_reference(state.mean_pva(),d,row_cone_offline::Interval(h))+state.error(d,row_cone_offline::Interval(h));
    EXPECT_LE(cell["axis_error"][0][d][0].get<double>(),value.lo+1e-12);EXPECT_GE(cell["axis_error"][0][d][1].get<double>(),value.hi-1e-12);
  }}}
}
TEST(CurrentCohort,HeldRejectsClockCapCenterNonfiniteAndRounding)
{
  const n::Envelope e;auto a=axes(),h=a;h[0]["current_time"]=1004.;
  EXPECT_THROW(p::continuous_snapshot(a,1005.,e,true,h),std::invalid_argument);
  h=a;h[0]["physical_jerk_cap"]=.002;
  EXPECT_THROW(p::continuous_snapshot(a,1005.,e,true,h),std::invalid_argument);
  h=a;h[0]["curve"]["mean_pva"][0]=.01;
  EXPECT_THROW(p::continuous_snapshot(a,1005.,e,true,h),std::invalid_argument);
  h=a;h[0]["current_lower"][0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(p::continuous_snapshot(a,1005.,e,true,h),std::invalid_argument);
  EXPECT_THROW(p::continuous_snapshot(a,1006.01,e,true,h),std::invalid_argument);
  std::fesetround(FE_UPWARD);
  EXPECT_THROW(p::continuous_snapshot(a,1005.,e,true,a),std::runtime_error);std::fesetround(FE_TONEAREST);
}
TEST(CurrentCohort,EveryRunIsKeptAndBadGridRejected)
{
  auto s=p::continuous_snapshot(axes(),1005.,n::Envelope{},true);for(auto & cell:s["cells"]) {cell["ideal_cell_sufficient"]=false;}
  s["cells"][0]["ideal_cell_sufficient"]=true;s["cells"][2]["ideal_cell_sufficient"]=true;s["cells"][199]["ideal_cell_sufficient"]=true;
  EXPECT_EQ(c::runs(s),c::Json({{0.,.005},{.01,.015},{.995,1.}}));s["cells"][2]["start"]=-1.;
  EXPECT_THROW(c::runs(s),std::invalid_argument);
}
