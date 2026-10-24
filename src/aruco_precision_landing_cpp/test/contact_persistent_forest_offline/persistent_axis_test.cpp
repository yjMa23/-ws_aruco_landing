// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "persistent_axis.hpp"
#include "continuous_snapshot.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cfenv>
#include <limits>
namespace p=aruco_precision_landing_cpp::persistent_forest_offline;
namespace f=aruco_precision_landing_cpp::incremental_halfspace_offline;
f::Specification product_spec()
{
  f::Specification s;s.harmonic=true;s.radius=.25;s.frequency=.5;
  s.scale={.01,8.,.5,.5,.25,.25,.25};return s;
}
TEST(ProductSupportBounds,AsymmetricPhysicalCornersAndZeroRadius)
{
  auto s=product_spec();const std::array<std::array<double,2>,2> ranges{{{-.1,.2},{-.3,.05}}};
  const auto bound=p::product_support_bounds(s,ranges);EXPECT_GE(bound[0],.1);EXPECT_NEAR(bound[0],.1,1e-12);EXPECT_GE(bound[1],.15);EXPECT_NEAR(bound[1],.15,1e-12);
  for(int j=0;j<2;++j) {for(double c:{ranges[j][0],0.,ranges[j][1]}) {for(double delta:{-s.radius,0.,s.radius}) {
        const long double physical=static_cast<long double>(delta)*s.scale[2+j]*c/s.scale[4+j];
        EXPECT_LE(std::abs(physical),static_cast<long double>(bound[j]));
  }}}
  s.radius=0.;for(double v:p::product_support_bounds(s,ranges)) {EXPECT_GE(v,0.);EXPECT_LT(v,1e-12);}
}
TEST(ProductSupportBounds,ExcludesOldNonphysicalMcCormickVertex)
{
  using Problem=aruco_precision_landing_cpp::native_support_offline::Problem;
  // x,z∈[-1,1]的旧McCormick面在x=z=0允许v=1，即便另有|x|≤.1。
  Problem problem{3,{-1.,-1.,-1.,1.,1.,-1.,-1.,1.,1.,1.,-1.,1.,1.,0.,0.,-1.,0.,0.},{1.,1.,1.,1.,.1,.1}};
  aruco_precision_landing_cpp::query_slot_offline::Support solver(problem);EXPECT_NEAR(solver.support(0,{0.,0.,1.}).upper,1.,1e-12);
  auto s=product_spec();s.radius=1.;s.scale.assign(7,1.);const auto beta=p::product_support_bounds(s,{{{-.1,.1},{0.,0.}}})[0];
  solver.append({3,{0.,0.,1.,0.,0.,-1.},{beta,beta}});EXPECT_NEAR(solver.support(0,{0.,0.,1.}).upper,.1,1e-12);
  for(double x:{-.1,0.,.1}) {for(double z:{-1.,0.,1.}) {EXPECT_LE(std::abs(x*z),beta);}}
}
TEST(ProductSupportBounds,RejectsInvalidCoordinatesRangesAndRounding)
{
  const std::array<std::array<double,2>,2> ranges{{{-.1,.2},{-.3,.05}}};auto s=product_spec();
  s.harmonic=false;EXPECT_THROW(p::product_support_bounds(s,ranges),std::invalid_argument);
  s=product_spec();s.scale.pop_back();EXPECT_THROW(p::product_support_bounds(s,ranges),std::invalid_argument);
  s=product_spec();s.scale[4]=0.;EXPECT_THROW(p::product_support_bounds(s,ranges),std::invalid_argument);
  s=product_spec();s.radius=-.1;EXPECT_THROW(p::product_support_bounds(s,ranges),std::invalid_argument);
  s=product_spec();auto bad=ranges;bad[0]={.3,.2};EXPECT_THROW(p::product_support_bounds(s,bad),std::invalid_argument);
  bad=ranges;bad[1][0]=-1.1;EXPECT_THROW(p::product_support_bounds(s,bad),std::invalid_argument);
  bad=ranges;bad[1][1]=std::numeric_limits<double>::infinity();EXPECT_THROW(p::product_support_bounds(s,bad),std::invalid_argument);
  const int mode=std::fegetround();std::fesetround(FE_DOWNWARD);EXPECT_THROW(p::product_support_bounds(s,ranges),std::runtime_error);std::fesetround(mode);
}
p::History affine()
{return {{0.,1.,.01},{.25,1.025,.01},{.5,1.05,.01},{.75,1.075,.01}};}
TEST(PersistentAxis,AffineAppendContainsFutureTruth)
{
  std::size_t events=0;p::Axis a(0,affine(),.75,[&](p::Json){++events;});a.append({1.,1.1,.01});auto r=a.predict(1.,true);ASSERT_TRUE(r["complete"].get<bool>());EXPECT_GT(events,0u);
  for(int k=0;k<3;++k) {const double t=1.+std::array<double,3>{.05,.25,1.}[k];EXPECT_LE(r["lower"][0][k].get<double>(),1.+.1*t);EXPECT_GE(r["upper"][0][k].get<double>(),1.+.1*t);}
  EXPECT_EQ(r["curve"],p::make_midpoint_reference(r["lower"],r["upper"],1.));EXPECT_EQ(r["H_s"],0);
}
TEST(PersistentAxis,ReadOnlyNumericProposalHookPreservesCurrentPrediction)
{
  std::size_t observed=0;std::vector<std::vector<double>> points;
  p::Axis plain(0,affine(),.75,[](p::Json){},true,true);
  p::Axis hooked(0,affine(),.75,[](p::Json){},true,true,[&](const p::ProposalView & v) {
    ++observed;EXPECT_FALSE(v.coefficients);EXPECT_TRUE(v.queries_accepted);EXPECT_EQ(v.samples,4u);
    EXPECT_EQ(v.problem.columns,2);EXPECT_EQ(v.observed,.75);points=v.points;
  });
  auto a=plain.predict(.75,true,true),b=hooked.predict(.75,true,true);a.erase("whole_s");b.erase("whole_s");
  EXPECT_EQ(a,b);EXPECT_EQ(observed,1u);ASSERT_EQ(points.size(),2u);for(const auto & x:points) {EXPECT_EQ(x.size(),2u);}
}
TEST(PersistentAxis,ProposalCallbackFailureLocksAxisInvalid)
{
  p::Axis a(0,affine(),.75,[](p::Json){},true,true,[](const p::ProposalView &) {throw std::runtime_error("proposal output failed");});
  EXPECT_THROW(a.predict(.75,true,true),std::runtime_error);const auto r=a.predict(.75,true,true);
  EXPECT_FALSE(r["complete"].get<bool>());EXPECT_EQ(r["reason"],"INTERNAL_FAILURE");EXPECT_EQ(r["H_s"],0);
}
TEST(PersistentAxis,InvalidObservationDoesNotAdvanceAndOldDataExpires)
{
  p::Axis a(0,affine(),.75,[](p::Json){});EXPECT_THROW(a.append({.75,1.,.01}),std::invalid_argument);
  EXPECT_THROW(a.append({1.,std::numeric_limits<double>::quiet_NaN(),.01}),std::invalid_argument);
  EXPECT_EQ(a.history().size(),4u);EXPECT_FALSE(a.predict(2.,false)["complete"].get<bool>());
  EXPECT_EQ(a.predict(2.,false)["reason"],"STALE");
}
TEST(PersistentAxis,ImpossibleAffineObservationOnlyRejectsConditionalClass)
{
  p::Axis a(0,affine(),.75,[](p::Json){});a.append({1.,50.,.01});auto r=a.predict(1.,true);EXPECT_FALSE(r["complete"].get<bool>());EXPECT_EQ(r["reason"],"EMPTY_CONDITIONAL_CLASS");
}
TEST(PersistentAxis,HarmonicAppendRetainsAnalyticFunction)
{
  p::History h;for(int k=0;k<12;++k) {const double t=k*.25;h.push_back({t,.2*std::sin(.5*t),.03});}
  p::Axis a(2,h,2.75,[](p::Json){});a.append({3.,.2*std::sin(1.5),.03});const auto r=a.predict(3.,false);ASSERT_TRUE(r["complete"].get<bool>());
  for(int k=0;k<3;++k) {const double t=3.+std::array<double,3>{.05,.25,1.}[k];const double y=.2*std::sin(.5*t);EXPECT_LE(r["lower"][0][k].get<double>(),y);EXPECT_GE(r["upper"][0][k].get<double>(),y);}
  EXPECT_EQ(r["curve"],p::make_midpoint_reference(r["lower"],r["upper"],3.));EXPECT_EQ(r["nominal"]["method"],"support_midpoint_hermite");
}
TEST(PersistentAxis,OptInRhsVersionsFollowCapProofAndRetainAnalyticTruth)
{
  p::History h;for(int k=0;k<12;++k) {const double t=k*.25;h.push_back({t,.2*std::sin(.5*t),.03});}
  std::vector<p::Json> events;p::Axis a(2,h,2.75,[&](p::Json e){events.push_back(std::move(e));},true);
  a.append({3.,.2*std::sin(1.5),.03});const auto out=a.predict(3.,true);ASSERT_TRUE(out["complete"].get<bool>());
  for(int k=0;k<3;++k) {const double truth=.2*std::sin(.5*(3.+std::array<double,3>{.05,.25,1.}[k]));EXPECT_LE(out["lower"][0][k].get<double>(),truth);EXPECT_GE(out["upper"][0][k].get<double>(),truth);}
  std::map<int,std::size_t> revisions;std::map<int,bool> pending;std::size_t changed=0;
  for(const auto & e:events) {
    if(e["record"]=="cap_event") {pending[e["leaf"]]=true;}
    if(e["record"]=="rhs_event") {
      const int id=e["leaf"];EXPECT_TRUE(pending[id]);EXPECT_EQ(e["previous_revision"],revisions[id]);
      EXPECT_EQ(e["rhs_revision"],revisions[id]+1);++revisions[id];pending[id]=false;changed+=e["changed_rows"].get<std::size_t>();
    }else if(e.contains("rhs_revision")) {EXPECT_EQ(e["rhs_revision"],revisions[e["leaf"]]);}
  }
  EXPECT_GT(changed,0u);for(const auto & e:pending) {EXPECT_FALSE(e.second);}
}
TEST(PersistentAxis,ProductBoundsHaveExplicitInitializationAndPreserveAnalyticTruth)
{
  p::History h;for(int k=0;k<12;++k) {const double t=k*.25;h.push_back({t,.2*std::sin(.5*t),.03});}
  std::vector<p::Json> events;p::Axis a(2,h,2.75,[&](p::Json e){events.push_back(std::move(e));},true,true);
  a.append({3.,.2*std::sin(1.5),.03});const auto out=a.predict(3.,true);ASSERT_TRUE(out["complete"].get<bool>());
  for(int k=0;k<3;++k) {const double truth=.2*std::sin(.5*(3.+std::array<double,3>{.05,.25,1.}[k]));EXPECT_LE(out["lower"][0][k].get<double>(),truth);EXPECT_GE(out["upper"][0][k].get<double>(),truth);}
  std::size_t initialized=0,updated=0;std::map<int,std::array<double,2>> bounds;
  for(const auto & e:events) {
    const auto kind=e["record"];
    if(kind=="product_bounds_initialized") {
      ++initialized;const int id=e["leaf"];EXPECT_EQ(e["initial_rows"].get<int>(),e["old_initial_rows"].get<int>()+4);
      bounds[id]=e["product_bounds"].get<std::array<double,2>>();
    }else if(kind=="rhs_event") {
      ++updated;const int id=e["leaf"];ASSERT_TRUE(bounds.count(id));const auto next=e["product_bounds"].get<std::array<double,2>>();
      for(int j=0;j<2;++j) {EXPECT_LE(next[j],bounds[id][j]);}bounds[id]=next;
    }
  }
  EXPECT_GT(initialized,0u);EXPECT_GT(updated,0u);
  EXPECT_THROW((p::Axis(2,h,2.75,[](p::Json){},false,true)),std::invalid_argument);
}

p::Json flat_axes()
{
  p::Json axes=p::Json::array();for(int j=0;j<6;++j) {
    const double offset=j==2?5.:0.;p::Json lo=p::Json::array(),hi=p::Json::array();
    for(int d=0;d<3;++d) {const double value=d==0?offset:0.;const double error=j==2 && d==0?.001:0.;lo.push_back({value-error,value-error,value-error});hi.push_back({value+error,value+error,value+error});}
    axes.push_back({{"complete",true},{"curve",{{"reference",1000.},{"offset",offset},{"frequency",0.},{"harmonic",false},{"coefficients",{0.,0.,0.,0.}}}},{"lower",lo},{"upper",hi},{"physical_derivative_cap456",{0.,0.,0.}}});
  }return axes;
}
TEST(PersistentContinuous,RetainsExactOriginalTaskEndpoint)
{
  aruco_precision_landing_cpp::native_continuous_offline::Envelope e;const auto r=p::continuous_snapshot(flat_axes(),1029.,e,true);
  EXPECT_EQ(r["ideal_inside_cells"].get<int>(),200);EXPECT_NEAR(r["longest_ideal_run_s"].get<double>(),1.,1e-12);
  EXPECT_LT(r["minimum_inside_ideal_gap_m"].get<double>(),.00101);
}
TEST(PersistentContinuous,IncompleteAxesAreRejected)
{
  aruco_precision_landing_cpp::native_continuous_offline::Envelope e;auto axes=flat_axes();axes[0]["complete"]=false;
  EXPECT_THROW(p::continuous_snapshot(axes,1005.,e,false),std::invalid_argument);
}

TEST(PersistentContinuous,UsesExactSumInsteadOfRoundedTaskEquality)
{
  aruco_precision_landing_cpp::native_continuous_offline::Envelope e;
  const auto below=p::continuous_snapshot(flat_axes(),1030.-.005,e,true);
  const auto above=p::continuous_snapshot(flat_axes(),1030.-.01,e,true);
  EXPECT_EQ(below["ideal_inside_cells"].get<int>(),1);
  EXPECT_EQ(above["ideal_inside_cells"].get<int>(),1);
  EXPECT_TRUE(below["cells"][0]["inside_original_task"].get<bool>());
  EXPECT_FALSE(above["cells"][1]["inside_original_task"].get<bool>());
}
TEST(PersistentContinuous,MidpointReferenceKeepsSupportAndTaskDomain)
{
  auto axes=flat_axes();const auto before=axes;
  for(auto & axis:axes) {axis["curve"]=p::make_midpoint_reference(axis["lower"],axis["upper"],1029.);}
  const auto r=p::continuous_snapshot(axes,1029.,aruco_precision_landing_cpp::native_continuous_offline::Envelope{},true);
  EXPECT_EQ(r["ideal_inside_cells"].get<int>(),200);EXPECT_LT(r["minimum_inside_ideal_gap_m"].get<double>(),.00101);
  for(int j=0;j<6;++j) {EXPECT_EQ(axes[j]["lower"],before[j]["lower"]);EXPECT_EQ(axes[j]["upper"],before[j]["upper"]);}
}
TEST(PersistentContinuous,RejectsUnknownReferenceAndForeignClock)
{
  auto axes=flat_axes();for(auto & a:axes) {a["curve"]=p::make_midpoint_reference(a["lower"],a["upper"],1005.);}
  const aruco_precision_landing_cpp::native_continuous_offline::Envelope e;
  axes[0]["curve"]["reference"]=1005.05;
  EXPECT_THROW(p::continuous_snapshot(axes,1005.,e,false),std::invalid_argument);
  axes[0]["curve"]["reference"]=1005.;axes[0]["curve"]["kind"]="unknown";
  EXPECT_THROW(p::continuous_snapshot(axes,1005.,e,false),std::invalid_argument);
  axes[0]["curve"]["kind"]="support_midpoint_hermite";axes[0]["curve"]["centers"].push_back({0.,0.,0.});
  EXPECT_THROW(p::continuous_snapshot(axes,1005.,e,false),std::invalid_argument);
}
TEST(PersistentContinuous,RejectsMalformedReferenceIntervalsBeforePublishing)
{
  auto a=flat_axes()[0];a["lower"][0][0]=100.;
  EXPECT_THROW(p::make_midpoint_reference(a["lower"],a["upper"],1005.),std::invalid_argument);
  a=flat_axes()[0];a["upper"][1]=p::Json::array();
  EXPECT_THROW(p::make_midpoint_reference(a["lower"],a["upper"],1005.),std::invalid_argument);
  a=flat_axes()[0];a["lower"][0][0]=true;
  EXPECT_THROW(p::make_midpoint_reference(a["lower"],a["upper"],1005.),std::invalid_argument);
}
TEST(CurrentStateAxis,SixCurrentSupportsAndCoastingShareLastObservation)
{
  std::vector<p::Json> records;p::Axis a(0,affine(),.75,[&](p::Json e){records.push_back(std::move(e));},true,true);
  const auto out=a.predict(.82337,true,true);ASSERT_TRUE(out["complete"].get<bool>());
  EXPECT_EQ(out["curve"]["kind"],"current_state_taylor");EXPECT_EQ(out["current_time"],.75);EXPECT_EQ(out["physical_jerk_cap"],0.);
  EXPECT_EQ(out["calls"],6);EXPECT_EQ(out["curve"]["reference"],.75);
  std::size_t proofs=0;for(const auto & e:records) {if(e["record"]=="current_query_proof") {
      ++proofs;EXPECT_EQ(e["supports"].size(),6u);EXPECT_EQ(e["query_time"],.75);EXPECT_EQ(e["time"],.82337);
      for(const auto & q:e["supports"]) {EXPECT_EQ(q["tau"],0.);}
  }}EXPECT_EQ(proofs,1u);
  for(int k=0;k<3;++k) {const double t=.82337+std::array<double,3>{.05,.25,1.}[k];
    EXPECT_LE(out["lower"][0][k].get<double>(),1.+.1*t);EXPECT_GE(out["upper"][0][k].get<double>(),1.+.1*t);}
  EXPECT_TRUE(a.predict(1.75,false,true)["complete"].get<bool>());
  EXPECT_EQ(a.predict(1.75001,false,true)["reason"],"STALE");
  EXPECT_THROW(a.predict(.74,false,true),std::invalid_argument);
}
TEST(CurrentStateAxis,HarmonicCurrentAndFutureTruthUsePhysicalJerk)
{
  p::History h;for(int k=0;k<12;++k) {const double t=k*.25;h.push_back({t,.2*std::sin(.5*t),.03});}
  p::Axis a(2,h,2.75,[](p::Json){},true,true);const auto out=a.predict(2.82337,true,true);ASSERT_TRUE(out["complete"].get<bool>());
  EXPECT_GT(out["physical_jerk_cap"].get<double>(),0.);EXPECT_LE(out["current_lower"][0].get<double>(),.2*std::sin(.5*2.75));
  EXPECT_GE(out["current_upper"][0].get<double>(),.2*std::sin(.5*2.75));
  for(int d=0;d<3;++d) {for(int k=0;k<3;++k) {const double t=2.82337+std::array<double,3>{.05,.25,1.}[k];
      const double truth=d==0?.2*std::sin(.5*t):(d==1?.1*std::cos(.5*t):-.05*std::sin(.5*t));
      EXPECT_LE(out["lower"][d][k].get<double>(),truth);EXPECT_GE(out["upper"][d][k].get<double>(),truth);
  }}
}
p::Json current_axes(double reference)
{
  auto axes=flat_axes();for(auto & a:axes) {const double value=a["lower"][0][0].get<double>()+.001;
    a["curve"]={{"kind","current_state_taylor"},{"reference",reference},{"mean_pva",{value,.01,0.}}};
    a["current_time"]=reference;a["current_lower"]={value-.001,.009,-.001};a["current_upper"]={value+.001,.011,.001};a["physical_jerk_cap"]=.002;
    // 测试参考中心必须与同一浮点中点表达式逐位相同。
    for(int d=0;d<3;++d) {a["curve"]["mean_pva"][d]=a["current_lower"][d].get<double>()/2.+a["current_upper"][d].get<double>()/2.;}
  }return axes;
}
TEST(CurrentStateContinuous,NonalignedAgeKeepsAllCellsAndOriginalTask)
{
  const auto out=p::continuous_snapshot(current_axes(1029.05337),1029.12674,aruco_precision_landing_cpp::native_continuous_offline::Envelope{},true);
  EXPECT_EQ(out["kind"],"current_state_taylor");EXPECT_EQ(out["cells"].size(),200u);EXPECT_FALSE(out.contains("anchor"));
  EXPECT_GT(out["cells"][0]["axis_error"][0][0][1].get<double>(),.001);
  EXPECT_FALSE(out["cells"][199]["inside_original_task"].get<bool>());
}
TEST(CurrentStateContinuous,RejectsMixedStaleFutureAndWrongCenter)
{
  const aruco_precision_landing_cpp::native_continuous_offline::Envelope e;auto axes=current_axes(1005.);
  EXPECT_THROW(p::continuous_snapshot(axes,1004.99,e,false),std::invalid_argument);
  EXPECT_THROW(p::continuous_snapshot(axes,1006.0001,e,false),std::invalid_argument);
  axes[1]=flat_axes()[1];
  EXPECT_THROW(p::continuous_snapshot(axes,1005.,e,false),std::invalid_argument);
  axes=current_axes(1005.);axes[2]["curve"]["mean_pva"][0]=0.;
  EXPECT_THROW(p::continuous_snapshot(axes,1005.,e,false),std::invalid_argument);
  axes=current_axes(1005.);axes[2]["current_time"]=1004.;
  EXPECT_THROW(p::continuous_snapshot(axes,1005.,e,false),std::invalid_argument);
}
