#include "entry_information.hpp"
#include "contact_window_test_fixture.hpp"
#include "runtime_control_ownership_test_fixture.hpp"
#include <gtest/gtest.h>
#include <fstream>
using namespace aruco_precision_landing_cpp;
namespace e=aruco_precision_landing_cpp::observed_static_offline;
namespace
{
const e::Json & fixture()
{static const auto data=[] {std::ifstream file(ENTRY_INFORMATION_REFERENCE_FIXTURE);return e::Json::parse(file);}();return data;}
ContactWindowInput input(int profile)
{
 const auto & d=fixture();const auto & p=d.at("profiles").at(profile);const auto x=d.at("state").get<std::array<double,10>>();const auto u=d.at("previous").get<std::array<double,4>>();TerminalNominalState state;state.position_com_ned_m={x[0],x[1],x[2]};state.velocity_com_ned_mps={x[3],x[4],x[5]};state.orientation_body_frd_to_ned={x[6],x[7],x[8],x[9]};TerminalNominalControl previous{u[0],{u[1],u[2],u[3]}};
 auto out=window_test::input(TerminalOfflineScenarioId::kStatic,state,previous,0,1);auto & f=out.forecast;auto & packet=f.packet;const double origin=p.at("origin");packet.epoch=d.at("epoch");packet.origin_time_s=packet.observation_time_s=packet.publish_time_s=packet.receive_time_s=origin;packet.maximum_observation_age_s=packet.maximum_transport_age_s=0.;packet.points.clear();packet.artifact_id="KNOWN_SYNTHETIC_INFORMATION_NUMERIC_FIXTURE";
 const auto motion=p.at("deck_motion").get<std::array<double,4>>();packet.deck_motion={motion[0],motion[1],motion[2],motion[3]};f.points.clear();auto & t=f.request.trajectory;t.epoch=packet.epoch;t.epoch_origin_s=t.source_time_s=t.evaluation_time_s=origin;t.nodes.clear();t.node_times_s.clear();
 for(const auto & row:p.at("forecast")){ContactPredictionPoint q;const auto vector=[](const e::Json & value){const auto a=value.get<std::array<double,3>>();return Eigen::Vector3d(a[0],a[1],a[2]);};q.mean.relative_time_s=row.at("tau");q.mean.position_ned_m=vector(row.at("p"));q.mean.velocity_ned_mps=vector(row.at("v"));q.mean.acceleration_ned_mps2=vector(row.at("a"));const auto qr=row.at("q_wxyz").get<std::array<double,4>>();q.mean.orientation_deck_to_ned={qr[0],qr[1],qr[2],qr[3]};q.mean.angular_velocity_ned_radps=vector(row.at("omega_ned"));q.mean.angular_acceleration_ned_radps2=vector(row.at("alpha_ned"));const auto b=row.at("balls").get<std::array<double,4>>();q.error={b[0],b[1],b[2],b[3]};q.required_channels=15;const auto k=packet.points.size();packet.points.push_back(q);f.points.push_back({origin+q.mean.relative_time_s,k});if(k%10==0){TerminalDeckNode node;node.position_ned_m=q.mean.position_ned_m;node.velocity_ned_mps=q.mean.velocity_ned_mps;node.orientation_deck_up_to_ned=q.mean.orientation_deck_to_ned;node.angular_velocity_deck_radps=q.mean.orientation_deck_to_ned.toRotationMatrix().transpose()*q.mean.angular_velocity_ned_radps;t.nodes.push_back(node);t.node_times_s.push_back(q.mean.relative_time_s);}}
 f.request.expected_epoch=packet.epoch;f.request.request_time_s=origin;f.initial.epoch=packet.epoch;f.initial.now_s=f.initial.execution_anchor_time_s=f.initial.interval_begin_s=f.initial.interval_end_s=origin;f.initial.execution.previous_thrust_error_n=.001;f.initial.execution.previous_rate_error_radps=.0001;out.terminal_times_s.clear();for(int k=1;k<=20;++k){out.terminal_times_s.push_back(origin+k/20.);}return out;
}
e::Json information(const ContactWindowInput & in,double cache_time=NAN,double next_time=NAN)
{
 const double now=in.forecast.initial.now_s;
 return e::entry_information(in,1030.,ContactPredictionPurpose::kOfflineKnownSynthetic,{},
   {std::isnan(cache_time)?now:cache_time,std::isnan(next_time)?now+.05:next_time,
    ownership_test::synthetic_limits().max_command_timestamp_gap_s});
}
// Only retag this KnownSynthetic numeric fixture's absolute origin; it is not a new Source receipt.
ContactWindowInput at_grid(int tick)
{
 auto in=input(1);auto & f=in.forecast;const double now=1000.+.05*tick;
 auto & p=f.packet;p.origin_time_s=p.observation_time_s=p.publish_time_s=p.receive_time_s=now;
 auto & t=f.request.trajectory;t.epoch_origin_s=t.source_time_s=t.evaluation_time_s=now;
 f.request.request_time_s=now;f.initial.now_s=f.initial.execution_anchor_time_s=
   f.initial.interval_begin_s=f.initial.interval_end_s=now;
 for(std::size_t k=0;k<f.points.size();++k){f.points[k].time_s=now+p.points[k].mean.relative_time_s;}
 in.terminal_times_s.clear();for(std::size_t k=1;k<t.node_times_s.size();++k){in.terminal_times_s.push_back(now+t.node_times_s[k]);}
 return in;
}
}
TEST(ObservedEntryInformation, Saved24DefersAnd28HasOnlyHalfSecondConfirmationPair)
{
 const auto a=information(input(0)),b=information(input(1));EXPECT_FALSE(a.at("information_ready").get<bool>());ASSERT_TRUE(b.at("information_ready").get<bool>());ASSERT_EQ(b.at("offers20").size(),20U);int count=0;for(const auto & row:b.at("offers20")){if(row.at("policy_eligible").get<bool>()){++count;EXPECT_EQ(row.at("N"),11);}}EXPECT_EQ(count,1);EXPECT_EQ(b.at("scope"),"INFORMATION_POLICY_ONLY_NOT_WITNESS");
}
TEST(ObservedEntryInformation, CurrentFloorCollisionAndH0NeverOpen)
{
 auto in=input(1);auto & state=in.forecast.initial.execution.state;const auto & deck=in.forecast.packet.points[0].mean;state.orientation_body_frd_to_ned=deck.orientation_deck_to_ned*Eigen::Quaterniond(0.,1.,0.,0.);state.position_com_ned_m=deck.position_ned_m-state.orientation_body_frd_to_ned.toRotationMatrix()*(in.forecast.request.parameters.r_bc_body_m-in.forecast.request.parameters.r_bg_body_m);state.velocity_com_ned_mps.setZero();in.forecast.request.x0=state;const auto result=information(in);EXPECT_FALSE(result.at("current39_nonnegative").get<bool>());EXPECT_FALSE(result.at("information_ready").get<bool>());for(auto & channel:in.forecast.packet.channels){channel.trusted_horizon_s=0.;}EXPECT_FALSE(information(in).at("source_valid").get<bool>());
}
TEST(ObservedEntryInformation, ActualAnchorMustBeAdjacentLastAdoptionAndSameControl)
{
 const auto in=input(1);e::EntryAnchor anchor{559,1027.95,1028.,in.forecast.packet.epoch,9,in.forecast.request.previous_control};EXPECT_TRUE(e::entry_anchor_matches(anchor,560,1028.,anchor.epoch,9,anchor.control));EXPECT_FALSE(e::entry_anchor_matches(anchor,561,1028.05,anchor.epoch,9,anchor.control));EXPECT_FALSE(e::entry_anchor_matches(anchor,560,1028.,anchor.epoch,10,anchor.control));auto other=anchor.control;other.collective_thrust_n+=.01;EXPECT_FALSE(e::entry_anchor_matches(anchor,560,1028.,anchor.epoch,9,other));
}
TEST(ObservedEntryInformation, FullPoolRotationProjectsWithoutChangingCursorMeaning)
{
 const auto in=input(1);const auto quality=information(in);const auto selected=e::entry_policy_search(in.terminal_times_s,quality,false,true,9,1030.);ASSERT_EQ(selected.times.size(),1U);EXPECT_EQ(selected.times[0],1028.55);EXPECT_EQ(selected.effective_offset,0U);const auto pending=e::entry_policy_search(in.terminal_times_s,quality,true,true,9,1030.);EXPECT_EQ(pending.times.size(),20U);EXPECT_EQ(pending.effective_offset,9U);
}
TEST(ObservedEntryInformation, TailBudgetAlwaysAppliesEvenWithPending)
{
 auto in=input(1);auto quality=information(in);for(auto & row:quality["offers20"]){row["policy_eligible"]=false;}const auto selected=e::entry_policy_search(in.terminal_times_s,quality,true,true,0,1029.55);ASSERT_EQ(selected.times.size(),11U);EXPECT_EQ(selected.times.back(),1028.55);EXPECT_EQ(selected.report.at("ordered_times").at(0),1028.55);
}
TEST(ObservedEntryInformation, OriginalNextCreationGapDefersBadActualGrids)
{
 for(int tick:{391,552}){
  const auto in=at_grid(tick);const double cache_time=1000.+.05*(tick-1),next=1000.+.05*(tick+1);
  ASSERT_GT(next-cache_time,ownership_test::synthetic_limits().max_command_timestamp_gap_s);
  const auto result=information(in,cache_time,next);ASSERT_TRUE(result.at("source_valid").get<bool>());
  EXPECT_FALSE(result.at("information_ready").get<bool>())<<tick;
  EXPECT_FALSE(result.at("cache_creation_pair").at("valid").get<bool>());
  EXPECT_EQ(result.at("cache_creation_pair").at("creation_gap_s"),next-cache_time);
  EXPECT_EQ(result.at("reason"),"TIME_CONTRACT_DEFERRED");
  const auto pending=e::entry_policy_search(in.terminal_times_s,result,true,true,9,1030.);
  EXPECT_EQ(pending.times.size(),20U);EXPECT_EQ(pending.effective_offset,9U);
 }
 const auto in=at_grid(560);const auto result=information(in,1000.+.05*559,1000.+.05*561);
 ASSERT_TRUE(result.at("source_valid").get<bool>());EXPECT_TRUE(result.at("information_ready").get<bool>());
 EXPECT_TRUE(result.at("cache_creation_pair").at("valid").get<bool>());
}
TEST(ObservedEntryInformation, MissingOrInvalidTimingNeverCreatesEntryPermission)
{
 const auto in=input(1);const double cap=ownership_test::synthetic_limits().max_command_timestamp_gap_s;
 for(const auto & timing:std::vector<e::EntryCacheTiming>{{},{1028.,INFINITY,cap},{1028.,1028.05,0.},
     {1028.05,1028.05,cap},{-1.,1028.05,cap}}){
  const auto result=e::entry_information(in,1030.,ContactPredictionPurpose::kOfflineKnownSynthetic,{},timing);
  ASSERT_TRUE(result.at("source_valid").get<bool>());EXPECT_FALSE(result.at("information_ready").get<bool>());
  EXPECT_FALSE(result.at("cache_creation_pair").at("valid").get<bool>());
 }
}

TEST(ObservedEntryInformation, ExplicitFirstConfirmationRequiresCurrentNextAndActualClock)
{
 for(const auto test:std::vector<std::pair<int,int>>{{100,12},{481,2},{560,11}}){
  const int tick=test.first,n=test.second;auto in=at_grid(tick);in.forecast.packet.sequence=tick+1;in.forecast.initial.source_sequence=tick+1;
  const double next=1000.+.05*(tick+1),actual=1000.+.05*(tick+n);
  const auto out=e::entry_information(in,1030.,ContactPredictionPurpose::kOfflineKnownSynthetic,{},
    {1000.+.05*(tick-1),next,ownership_test::synthetic_limits().max_command_timestamp_gap_s,
      ContactObservedClockGrid{1000.,static_cast<std::uint64_t>(tick),static_cast<std::uint64_t>(tick)}});
  ASSERT_TRUE(out.at("source_valid").get<bool>());ASSERT_TRUE(out.at("first_confirmation_clock_grid_valid").get<bool>());
  const auto & row=out.at("offers20").at(n-1);
  EXPECT_EQ(row.at("T_next"),next+in.forecast.request.trajectory.node_times_s[n-1]);EXPECT_EQ(row.at("T_actual"),actual);
  EXPECT_EQ(row.at("first_confirmation_clock_pair").get<bool>(),tick==560);
  if(tick!=560){EXPECT_FALSE(row.at("policy_eligible").get<bool>());}
  else{EXPECT_TRUE(row.at("policy_eligible").get<bool>());EXPECT_TRUE(out.at("information_ready").get<bool>());}
  EXPECT_FALSE(out.at("offers20").at(0).at("first_confirmation_clock_pair").get<bool>());
  const auto pending=e::entry_policy_search(in.terminal_times_s,out,true,true,9,1030.);
  EXPECT_EQ(pending.times.size(),20U);EXPECT_EQ(pending.effective_offset,9U);
 }
}
TEST(ObservedEntryInformation, MissingLegacyGridStaysLegacyButInvalidExplicitGridDefers)
{
 auto in=at_grid(560);in.forecast.packet.sequence=561;in.forecast.initial.source_sequence=561;
 const auto legacy=information(in);ASSERT_TRUE(legacy.at("information_ready").get<bool>());
 EXPECT_TRUE(legacy.at("observed_clock_grid").is_null());EXPECT_FALSE(legacy.at("first_confirmation_clock_grid_valid").get<bool>());
 for(const auto & row:legacy.at("offers20")){EXPECT_FALSE(row.at("first_confirmation_clock_pair").get<bool>());}
 for(const auto & grid:std::vector<ContactObservedClockGrid>{{1001.,560,560},{1000.,559,560},{1000.,561,561}}){
  const auto out=e::entry_information(in,1030.,ContactPredictionPurpose::kOfflineKnownSynthetic,{},
    {1027.95,1028.05,ownership_test::synthetic_limits().max_command_timestamp_gap_s,grid});
  ASSERT_TRUE(out.at("source_valid").get<bool>());EXPECT_FALSE(out.at("first_confirmation_clock_grid_valid").get<bool>());
  EXPECT_FALSE(out.at("information_ready").get<bool>());
 }
 auto aliased=at_grid(101);aliased.forecast.packet.sequence=102;aliased.forecast.initial.source_sequence=102;
 const double wrong_next=aliased.forecast.initial.now_s+.05;
 ASSERT_NE(wrong_next,1000.+.05*102);
 const auto out=e::entry_information(aliased,1030.,ContactPredictionPurpose::kOfflineKnownSynthetic,{},
   {1005.,wrong_next,ownership_test::synthetic_limits().max_command_timestamp_gap_s,ContactObservedClockGrid{1000.,101,101}});
 EXPECT_FALSE(out.at("first_confirmation_clock_grid_valid").get<bool>());EXPECT_FALSE(out.at("information_ready").get<bool>());
}
