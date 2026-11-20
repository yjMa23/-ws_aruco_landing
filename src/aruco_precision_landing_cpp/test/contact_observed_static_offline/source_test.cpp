// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_global_position_publication_offline/test_input.hpp"
#include <gtest/gtest.h>
#ifndef OBSERVED_STATIC_IDENTITY_ONLY
#include "sensor_source.hpp"
#include <cfenv>
#include <limits>
#endif

namespace g=aruco_precision_landing_cpp::global_position_publication_offline;
namespace p=aruco_precision_landing_cpp::physical_interpolation_offline;

TEST(ObservedStaticIdentity,ExplicitCurrentCountDoesNotPretendToBeOriginal171)
{
  auto input=test_input::source(false,1);auto & axis=input["axes"][0];
  axis["expected_samples"]=93;axis["models"][0]["samples"]=93;
  EXPECT_NO_THROW(p::prepare(axis,input["reference_axes"][0],1009.65,0.,.16));
#ifndef OBSERVED_STATIC_IDENTITY_ONLY
  const auto core=g::Clock::now();auto owner=g::prepare(input,test_input::owner(0,0,1),0,core,test_input::deadline());
  ASSERT_TRUE(owner.ready)<<owner.journal;
  const auto result=g::transact(input,0,{&owner},core,test_input::deadline());
  EXPECT_TRUE(result.complete)<<result.journal;
#endif
}

TEST(ObservedStaticIdentity,DefaultAndMismatchedCountsFailClosed)
{
  auto input=test_input::source(false,1);auto & axis=input["axes"][0];axis["models"][0]["samples"]=93;
  EXPECT_THROW(p::prepare(axis,input["reference_axes"][0],1009.65,0.,.16),std::exception);
  axis["expected_samples"]=94;
  EXPECT_THROW(p::prepare(axis,input["reference_axes"][0],1009.65,0.,.16),std::exception);
#ifndef OBSERVED_STATIC_IDENTITY_ONLY
  axis["expected_samples"]=93;const auto core=g::Clock::now();
  auto owner=g::prepare(input,test_input::owner(0,0,1),0,core,test_input::deadline());ASSERT_TRUE(owner.ready);
  axis["expected_samples"]=94;axis["models"][0]["samples"]=94;
  EXPECT_FALSE(g::transact(input,0,{&owner},core,test_input::deadline()).complete);
  EXPECT_EQ(owner.upper_calls,0);
#endif
}

#ifndef OBSERVED_STATIC_IDENTITY_ONLY
namespace s=aruco_precision_landing_cpp::observed_static_offline;
namespace
{
s::PhysicalForecast physical_fixture()
{
  namespace n=aruco_precision_landing_cpp::native_continuous_offline;
  std::array<n::Cell,200> cells{};for(int k=0;k<200;++k) {cells[k].left=k/200.;cells[k].right=(k+1)/200.;}
  g::Mean mean{};mean[0]={.1,.1,0.};
  return {mean,g::old::snapshot(cells,mean,1000.),g::Json::array({0,1,2,3,4,5}),
    {{"schema","physical_forecast_v1"},{"origin",1000.},{"observation_sequence",7},{"numeric_complete",true},{"source_registered",false}}};
}
g::Json physical_frame(bool requested=true,bool ready=true,bool failed=false)
{return {{"origin",1000.},{"sequence",7},{"ready",ready},{"failed",failed},{"physical_refinement_requested",requested},
    {"publication","ORIGINAL_STRIP"},{"world_publication","ORIGINAL_WORLD"},{"strip_mean_pva","ORIGINAL_MEAN"},{"current_mean_pva","ORIGINAL_CURRENT"}};}
g::Json physical_anchor()
{return {{"time_s",1000.},{"body_position_ned",{.2,0.,0.}},{"body_velocity_ned",{.2,0.,0.}}};}
}
TEST(ObservedPhysicalSourceWrapper,DisabledUnreadyAndFailedNeverComputeOrReuse)
{
  for(const auto flags:std::array<std::array<bool,3>,3>{{{{false,true,false}},{{true,false,false}},{{true,true,true}}}}) {
    auto frame=physical_frame(flags[0],flags[1],flags[2]);const auto old=frame;int calls=0,records=0,admissions=0;
    EXPECT_NO_THROW(s::append_physical_refinement(frame,nullptr,[&]()->s::PhysicalForecast{++calls;throw std::runtime_error("must not compute");},[&](g::Json){++records;},[&]{++admissions;}));
    EXPECT_EQ(calls,0);EXPECT_EQ(records,0);EXPECT_EQ(admissions,0);EXPECT_EQ(frame,old);
  }
  using DefaultCall=decltype(std::declval<s::Source &>().step(0,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),std::filesystem::path{}));
  static_assert(std::is_same<DefaultCall,g::Json>::value,"old four-argument callers require the default false parameter");
}
TEST(ObservedPhysicalSourceWrapper,WorldRoundingAndUniqueEndBindOnlyTheIndependentBlock)
{
  auto frame=physical_frame();const auto old=frame;std::vector<g::Json> records;int calls=0;
  auto build=[&]{++calls;return physical_fixture();};auto emit=[&](g::Json r){records.push_back(std::move(r));};
  s::append_physical_refinement(frame,physical_anchor(),build,emit,[]{});
  ASSERT_TRUE(frame.contains("physical_refinement"));ASSERT_EQ(records.size(),1u);EXPECT_EQ(calls,1);
  auto end=records[0];EXPECT_EQ(end["record"],"physical_refinement_end");end.erase("record");EXPECT_EQ(end,frame["physical_refinement"]);
  for(const char * key:{"publication","world_publication","strip_mean_pva","current_mean_pva"}) {EXPECT_EQ(frame[key],old[key]);}
  const auto & block=frame["physical_refinement"];EXPECT_EQ(block["schema"],"physical_forecast_v1");
  EXPECT_DOUBLE_EQ(block["world_mean_pva"][0][0].get<double>(),.1+.2);EXPECT_DOUBLE_EQ(block["world_mean_pva"][0][1].get<double>(),.1+.2);
  const double residual=-std::ldexp(1.,-55);
  EXPECT_LE(block["coordinate_rounding"]["delta_p"][0][0].get<double>(),residual);EXPECT_GE(block["coordinate_rounding"]["delta_p"][0][1].get<double>(),residual);
  EXPECT_EQ(block["world_publication"]["cells"].size(),200u);EXPECT_FALSE(block.contains("forecast"));EXPECT_FALSE(block.contains("verified"));
  EXPECT_THROW(s::append_physical_refinement(frame,physical_anchor(),build,emit,[]{}),std::exception);EXPECT_EQ(records.size(),1u);EXPECT_EQ(calls,1);
}
TEST(ObservedPhysicalSourceWrapper,MathIdentityWorldBudgetAndEmitErrorsCannotAttachPartialBlock)
{
  int records=0;auto emit=[&](g::Json){++records;};auto build=[]{return physical_fixture();};
  auto frame=physical_frame();const auto old=frame;
  EXPECT_THROW(s::append_physical_refinement(frame,physical_anchor(),[]()->s::PhysicalForecast{throw std::runtime_error("math");},emit,[]{}),std::exception);
  EXPECT_EQ(frame,old);EXPECT_EQ(records,0);
  EXPECT_THROW(s::append_physical_refinement(frame,physical_anchor(),[]{auto f=physical_fixture();f.summary["origin"]=1000.05;return f;},emit,[]{}),std::exception);
  EXPECT_EQ(frame,old);EXPECT_EQ(records,0);
  auto bad=physical_anchor();bad["body_position_ned"][0]=std::numeric_limits<double>::infinity();
  EXPECT_THROW(s::append_physical_refinement(frame,bad,build,emit,[]{}),std::exception);EXPECT_EQ(frame,old);EXPECT_EQ(records,0);
  EXPECT_THROW(s::append_physical_refinement(frame,physical_anchor(),build,emit,[]{throw std::runtime_error("budget");}),std::exception);
  EXPECT_EQ(frame,old);EXPECT_EQ(records,0);
  EXPECT_THROW(s::append_physical_refinement(frame,physical_anchor(),build,[](g::Json){throw std::runtime_error("storage");},[]{}),std::exception);
  EXPECT_EQ(frame,old);
}
TEST(ObservedPhysicalSourceWrapper,WrongRoundingAndLateAdmissionDoNotEmitSuccessEnd)
{
  const auto forecast=physical_fixture();auto frame=physical_frame();const auto old=frame;int records=0,admissions=0;
  auto build=[&]{return forecast;};auto emit=[&](g::Json){++records;};
  const int rounding=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  EXPECT_THROW(s::append_physical_refinement(frame,physical_anchor(),build,emit,[]{}),std::exception);
  ASSERT_EQ(std::fesetround(rounding),0);EXPECT_EQ(records,0);EXPECT_EQ(frame,old);
  EXPECT_THROW(s::append_physical_refinement(frame,physical_anchor(),build,emit,[&]{if(++admissions==3) {throw std::runtime_error("late budget");}}),std::exception);
  EXPECT_EQ(admissions,3);EXPECT_EQ(records,0);EXPECT_EQ(frame,old);
}
TEST(ObservedStaticCoordinates,NonzeroRoundingResidualEnlargesTheWholeCellEnclosure)
{
  namespace n=aruco_precision_landing_cpp::native_continuous_offline;
  std::array<n::Cell,200> cells{};for(int k=0;k<200;++k) {cells[k].left=k/200.;cells[k].right=(k+1)/200.;}
  g::Mean strip{},world{};strip[0]={.1,.1,0.};world=strip;world[0]={.1+.2,.1+.2,0.};
  const auto original=g::old::snapshot(cells,strip,1000.);
  const g::Json anchor={{"time_s",1000.},{"body_position_ned",{.2,0.,0.}},{"body_velocity_ned",{.2,0.,0.}}};
  const auto output=s::to_world_publication(original,strip,world,anchor,1000.);
  // binary64(.1)+binary64(.2)-binary64(.1+.2)的精确残差是-2^-55。
  const double residual=-std::ldexp(1.,-55);const auto & rounding=output.at("coordinate_rounding");
  for(const char * key:{"delta_p","delta_v"}) {
    EXPECT_LT(rounding.at(key)[0][0].get<double>(),0.);
    EXPECT_LE(rounding.at(key)[0][0].get<double>(),residual);EXPECT_GE(rounding.at(key)[0][1].get<double>(),residual);
  }
  const auto & updated=output.at("world_publication").at("cells");ASSERT_EQ(updated.size(),200u);
  for(int k=0;k<200;++k) {
    const auto & error=updated[k].at("axis_error")[0];
    const long double a=static_cast<long double>(residual)*(1.L+cells[k].left),b=static_cast<long double>(residual)*(1.L+cells[k].right);
    EXPECT_LE(static_cast<long double>(error[0][0].get<double>()),b);
    EXPECT_GE(static_cast<long double>(error[0][1].get<double>()),a);
    EXPECT_LE(error[1][0].get<double>(),residual);EXPECT_GE(error[1][1].get<double>(),residual);
    EXPECT_EQ(error[2],original.at("cells")[k].at("axis_error")[0][2]);
    EXPECT_GE(updated[k].at("balls")[0].get<double>(),original.at("cells")[k].at("balls")[0].get<double>());
  }
  world[3][0]=.01;
  EXPECT_THROW(s::to_world_publication(original,strip,world,anchor,1000.),std::exception);
}

TEST(ObservedStaticSensor,OriginalDevelopmentGoldenSamplesIncludingLostImages)
{
  // 原generate-controller-development输出的固定行；运行测试不读取任何旧预测或support。
  const std::map<int,std::array<double,7>> golden{
    {0,{-0.0097567936897611958,0.0089274878846138262,4.991203252755958,0.0012857312715589856,0.99999786774457544,-0.0012727062615931302,0.00099580127117915415}},
    {119,{-1.1922671458002454,0.58965262361363568,4.9927858021812686,0.0018893838380335979,0.99999442895321045,0.001991717423989276,0.0018987767004043027}},
    {120,{-1.2153900705318434,0.59914895924360867,5.0201713633766154,-0.0025974555485034903,0.99999272861554866,0.0013509202824914224,-0.0024435537836604198}},
    {247,{-2.4642214873576913,1.2512847445531923,4.9776388097405269,-1.4629703991666816e-05,0.99999993065968729,0.00023337805287568293,-0.00028982973781952463}}};
  s::Sensor sensor;
  for(int tick=0;tick<=247;++tick) {
    const double t=tick*.05;const auto row=sensor.sample(tick,Eigen::Vector3d(.2*t,-.1*t,-5.),Eigen::Vector3d(.2,-.1,0.));
    if(!golden.count(tick)) {continue;}const auto & expected=golden.at(tick);
    for(int axis=0;axis<3;++axis) {EXPECT_DOUBLE_EQ(row["relative_position_ned"][axis].get<double>(),expected[axis]);}
    for(int component=0;component<4;++component) {EXPECT_DOUBLE_EQ(row["quaternion_wxyz"][component].get<double>(),expected[3+component]);}
    EXPECT_EQ(row["available"].get<bool>(),tick!=120);
  }
}

TEST(ObservedStaticIdentity,AdmissionFailureClosesWithoutReenteringRejectedGate)
{
  const auto input=test_input::source(false,1);const auto core=g::Clock::now();int calls=0;
  const auto owner=g::prepare(input,test_input::owner(0,0,1),0,core,test_input::deadline(),{},[&]{++calls;throw std::runtime_error("BLOCKED_STORAGE");});
  EXPECT_FALSE(owner.ready);EXPECT_EQ(calls,1);EXPECT_FALSE(owner.journal.empty());
}

TEST(ObservedStaticSensor,CurrentBodyMotionCancelsInOriginalFixedReference)
{
  s::Sensor fixed,moving;const Eigen::Vector3d anchor(.04,-.025,-5.),v(.2,-.1,0.);
  for(int tick=0;tick<=600;++tick) {
    const double t=.05*tick;const Eigen::Vector3d body=anchor+Eigen::Vector3d(.3*t*t,-.2*t*t,.1*t);
    const auto a=fixed.sample(tick,anchor,v),b=moving.sample(tick,body,tick?Eigen::Vector3d(.6*t,-.4*t,.1):v);
    EXPECT_EQ(a["available"],b["available"]);EXPECT_EQ(a["quaternion_wxyz"],b["quaternion_wxyz"]);
    if(!a["available"].get<bool>()) {continue;}
    for(int axis=0;axis<3;++axis) {
      EXPECT_NEAR(a["values"][axis].get<double>(),b["values"][axis].get<double>(),1e-12);
      const double n=a["relative_position_ned"][axis].get<double>()+anchor[axis];
      EXPECT_LE(std::abs(b["values"][axis].get<double>()+anchor[axis]+v[axis]*t),b["errors"][axis].get<double>());
      EXPECT_NEAR(b["relative_position_ned"][axis].get<double>()+body[axis],n,1e-12);
    }
  }
}

TEST(ObservedStaticSensor,OriginalDropoutAndYawReacquisitionArePreserved)
{
  s::Sensor sensor;int available=0,recaptures=0;
  for(int tick=0;tick<=600;++tick) {
    const auto row=sensor.sample(tick,Eigen::Vector3d(0.,0.,-5.),Eigen::Vector3d::Zero());
    const int loss=tick%300,phase=row["dropout_phase"];
    EXPECT_EQ(row["available"].get<bool>(),(tick+phase)%31>=2&&!(loss>=120&&loss<=128)&&!(loss>=200&&loss<=246));
    available+=row["available"].get<bool>();recaptures+=row["recapture"].get<bool>();
  }
  EXPECT_GT(available,400);EXPECT_EQ(recaptures,2);
  EXPECT_THROW(sensor.sample(601,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero()),std::invalid_argument);
}

TEST(ObservedStaticSensor,RejectedIdentityDoesNotConsumeNoiseOrHistory)
{
  s::Sensor sensor,fresh;const Eigen::Vector3d p(0.,0.,-5.),v=Eigen::Vector3d::Zero();
  EXPECT_THROW(sensor.sample(1,p,v),std::invalid_argument);
  Eigen::Vector3d invalid=p;invalid.x()=std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(sensor.sample(0,invalid,v),std::invalid_argument);
  EXPECT_EQ(sensor.sample(0,p,v),fresh.sample(0,p,v));
  EXPECT_THROW(sensor.sample(0,p,v),std::invalid_argument);
  EXPECT_EQ(sensor.sample(1,p,v),fresh.sample(1,p,v));
}
#endif

#ifndef OBSERVED_STATIC_IDENTITY_ONLY
#include <cfenv>
#include <cstdlib>
#include <fstream>
namespace
{
s::Json velocity_fixture()
{
#ifdef VELOCITY_INTERSECTION_FIXTURE
  const std::filesystem::path path(VELOCITY_INTERSECTION_FIXTURE);
#else
  const auto path=std::filesystem::path(__FILE__).parent_path()/"fixtures/frame193_velocity.json";
#endif
  std::ifstream input(path);if(!input) {throw std::runtime_error("velocity unit fixture missing");}
  s::Json value;input>>value;
  if(value.at("schema")!="certified_velocity_intersection_fixture_v1") {throw std::runtime_error("velocity unit fixture schema");}
  return value;
}
struct VelocityUnit
{
  s::Json axes=s::Json::array(),mean=s::Json::array(),publication;
  VelocityUnit()
  {
    std::array<aruco_precision_landing_cpp::native_continuous_offline::Cell,200> cells{};
    g::Mean centers{};
    for(int axis=0;axis<6;++axis) {
      axes.push_back({{"current_time",1000.},{"current_lower",{-1.,-.02,-.1}},{"current_upper",{1.,.02,.1}},
        {"physical_jerk_cap",.2},{"curve",{{"kind","current_state_taylor"},{"reference",1000.},{"mean_pva",{0.,0.,0.}}}}});
      mean.push_back({0.,0.,0.});
    }
    for(int k=0;k<200;++k) {cells[k].left=k/200.;cells[k].right=(k+1)/200.;
      for(int axis=0;axis<3;++axis) {cells[k].error[axis][1]={-1.,1.};}}
    publication=g::old::snapshot(cells,centers,1000.);
  }
};
}
TEST(ObservedStaticVelocityIntersection,SavedFrame193WholeCellsRemoveOnlyKnownVelocityNecessaryBlock)
{
  const auto f=velocity_fixture();const auto & rounding=f.at("coordinate_rounding");
  const auto strip=s::intersect_current_translation_velocity(f.at("strip_publication"),f.at("reference_axes"),
    rounding.at("strip_mean_pva"),f.at("origin"));
  const auto world=s::to_world_publication(strip,rounding.at("strip_mean_pva"),rounding.at("world_mean_pva"),
    rounding.at("anchor"),f.at("origin"));
  EXPECT_EQ(world.at("coordinate_rounding"),rounding);
  const double old_radius=std::max(f.at("world_publication").at("cells")[19].at("balls")[1].get<double>(),
    f.at("world_publication").at("cells")[20].at("balls")[1].get<double>());
  const auto & updated=world.at("world_publication");
  const double next_radius=std::max(updated.at("cells")[19].at("balls")[1].get<double>(),updated.at("cells")[20].at("balls")[1].get<double>());
  EXPECT_GT(old_radius,.035);EXPECT_LT(next_radius,.035);EXPECT_NEAR(next_radius,.016375648924511328,1e-10);
  for(const auto & pair:std::array<std::pair<s::Json,s::Json>,2>{{{f.at("strip_publication"),strip},{f.at("world_publication"),updated}}}) {
    const auto & old=pair.first;const auto & next=pair.second;ASSERT_EQ(next.at("cells").size(),200u);
    for(const auto & item:old.items()) {if(item.key()!="cells") {EXPECT_EQ(next.at(item.key()),item.value());}}
    for(int k=0;k<200;++k) {const auto & a=old.at("cells")[k];const auto & b=next.at("cells")[k];
      for(const auto & item:a.items()) {if(item.key()!="axis_error"&&item.key()!="balls") {EXPECT_EQ(b.at(item.key()),item.value());}}
      for(int axis=0;axis<6;++axis) {for(int d=0;d<3;++d) {
        if(axis<3&&d==1) {EXPECT_GE(b.at("axis_error")[axis][d][0].get<double>(),a.at("axis_error")[axis][d][0].get<double>());
          EXPECT_LE(b.at("axis_error")[axis][d][1].get<double>(),a.at("axis_error")[axis][d][1].get<double>());}
        else {EXPECT_EQ(b.at("axis_error")[axis][d],a.at("axis_error")[axis][d]);}
      }}
      for(int channel:{0,2,3}) {EXPECT_EQ(b.at("balls")[channel],a.at("balls")[channel]);}
      EXPECT_LE(b.at("balls")[1].get<double>(),a.at("balls")[1].get<double>());
    }
  }
  if(const char * path=std::getenv("VELOCITY_INTERSECTION_OUTPUT");path&&!::testing::Test::HasFailure()) {
    ASSERT_FALSE(std::filesystem::exists(path));std::ofstream output(path);
    output<<s::Json{{"publication",strip},{"world_publication",updated}}.dump()<<'\n';output.close();ASSERT_FALSE(output.fail());
  }
}
TEST(ObservedStaticVelocityIntersection,EntireClosedCellKeepsAccelerationAndNonzeroJerk)
{
  VelocityUnit f;const auto output=s::intersect_current_translation_velocity(f.publication,f.axes,f.mean,1000.);
  for(int k=0;k<200;++k) {
    const long double end=static_cast<double>(k+1)/200.;
    const long double radius=static_cast<long double>(.02)+end*static_cast<long double>(.1)+static_cast<long double>(.2)*end*end/2;
    const auto & value=output.at("cells")[k].at("axis_error")[0][1];
    EXPECT_LE(static_cast<long double>(value[0].get<double>()),-radius);
    EXPECT_GE(static_cast<long double>(value[1].get<double>()),radius);
    EXPECT_LT(static_cast<long double>(value[1].get<double>())-radius,1e-12L);
  }
}
TEST(ObservedStaticVelocityIntersection,IntersectionMayTightenEitherBothOrNeitherSide)
{
  VelocityUnit f;
  const std::array<std::array<double,2>,4> old{{{{-.2,.2}},{{-.2,.001}},{{-.001,.2}},{{-.001,.001}}}};
  for(const auto & bounds:old) {auto publication=f.publication;
    publication["cells"][0]["axis_error"][0][1]=bounds;
    const auto output=s::intersect_current_translation_velocity(publication,f.axes,f.mean,1000.);
    const auto value=output["cells"][0]["axis_error"][0][1];
    EXPECT_GE(value[0].get<double>(),bounds[0]);EXPECT_LE(value[1].get<double>(),bounds[1]);
    if(bounds[0]==-.001) {EXPECT_DOUBLE_EQ(value[0].get<double>(),bounds[0]);}
    if(bounds[1]==.001) {EXPECT_DOUBLE_EQ(value[1].get<double>(),bounds[1]);}
  }
}
TEST(ObservedStaticVelocityIntersection,ClockCenterAndCompleteReferenceIdentityFailClosed)
{
  VelocityUnit f;
  for(int changed=0;changed<7;++changed) {auto axes=f.axes,mean=f.mean;
    if(changed==0) {axes[0]["current_time"]=1000.001;}
    if(changed==1) {axes[1]["curve"]["reference"]=999.999;}
    if(changed==2) {axes[2]["curve"]["mean_pva"][1]=.001;}
    if(changed==3) {mean[0][0]=.001;}
    if(changed==4) {axes[0]["current_lower"][1]=-.03;}
    if(changed==5) {axes[5]["curve"]["mean_pva"][0]=.001;}
    if(changed==6) {axes.erase(axes.begin());}
    EXPECT_THROW(s::intersect_current_translation_velocity(f.publication,axes,mean,1000.),std::exception);
  }
  EXPECT_THROW(s::intersect_current_translation_velocity(f.publication,f.axes,f.mean,std::numeric_limits<double>::infinity()),std::exception);
}
TEST(ObservedStaticVelocityIntersection,InvalidIntervalsJerkCellCoverageOrEmptyIntersectionReject)
{
  VelocityUnit f;
  for(int changed=0;changed<15;++changed) {auto axes=f.axes,publication=f.publication,mean=f.mean;
    if(changed==0) {axes[0]["physical_jerk_cap"]=-.01;}
    if(changed==1) {axes[0]["physical_jerk_cap"]=std::numeric_limits<double>::infinity();}
    if(changed==2) {axes[0]["current_lower"][2]=1.;}
    if(changed==3) {publication["cells"].erase(publication["cells"].begin());}
    if(changed==4) {publication["cells"][0]["start"]=-.001;}
    if(changed==5) {publication["cells"][0]["axis_error"][0][1]={1.,2.};}
    if(changed==6) {publication["cells"][5]["axis_error"][4][2]={2.,1.};}
    if(changed==7) {publication["cells"][5]["axis_error"][0][0][0]=std::numeric_limits<double>::quiet_NaN();}
    if(changed==8) {axes[0]["current_lower"].push_back(0.);}
    if(changed==9) {mean[0].push_back(0.);}
    if(changed==10) {publication["cells"][0]["axis_error"][0][1].push_back(0.);}
    if(changed==11) {axes[0]["current_upper"].push_back(0.);}
    if(changed==12) {axes[0]["curve"]["mean_pva"].push_back(0.);}
    if(changed==13) {axes[0]["curve"]["kind"]="unknown_reference";}
    if(changed==14) {axes[0]["physical_jerk_cap"]=std::numeric_limits<double>::max();
      axes[0]["current_lower"][2]=-std::numeric_limits<double>::max();axes[0]["current_upper"][2]=std::numeric_limits<double>::max();}
    EXPECT_THROW(s::intersect_current_translation_velocity(publication,axes,mean,1000.),std::exception);
  }
}
TEST(ObservedStaticVelocityIntersection,OriginalRoundingEnvironmentIsRequired)
{
  VelocityUnit f;const int old=std::fegetround();ASSERT_EQ(std::fesetround(FE_DOWNWARD),0);
  EXPECT_THROW(s::intersect_current_translation_velocity(f.publication,f.axes,f.mean,1000.),std::exception);
  ASSERT_EQ(std::fesetround(old),0);
}
#endif
