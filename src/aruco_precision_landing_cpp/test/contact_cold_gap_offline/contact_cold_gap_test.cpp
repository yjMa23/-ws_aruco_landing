// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
// Test-only reuse of the SHA-frozen input and complete coverage exporter; filters keep
// the original registered tests as separate default-false regression/negative controls.
#include "../contact_variant_reservation_offline/contact_variant_reservation_test.cpp"
namespace aruco_precision_landing_cpp
{
namespace
{
void cold_case(int index, bool require_bound)
{
  const auto & row=frozen_variant_requests[index];auto in=frozen_input(row);
  ASSERT_FALSE(std::filesystem::exists(row.stem+"_request.json"));
  if(row.variant!=1){ContactTerminalCandidate binder(window_test::synthetic_epoch());const auto result=binder.evaluate(in);save(row,in,binder,result);
    ASSERT_TRUE(binder.diagnostics());if(require_bound){ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;EXPECT_LE(result.elapsed_s,.05);}return;}
  in.use_cold_gap_reservation=true;const auto lower=ContactCandidateReservation::cold_gap_seed(in.request,in.packet,in.initial.execution,in.thrust_error_n,in.rate_error_radps);ASSERT_TRUE(lower);
  ContactTerminalCandidate binder(window_test::synthetic_epoch());const auto result=binder.evaluate(in);save(row,in,binder,result);
  std::ofstream f(row.stem+"_seed.json");f<<std::setprecision(17);f<<"{\"enabled\":true,\"uav\":";
  emit(f,std::array<double,4>{in.initial.execution.uav.position_m,in.initial.execution.uav.velocity_mps,in.initial.execution.uav.orientation_rad,in.initial.execution.uav.angular_velocity_radps});
  f<<",\"uav_motion\":";const auto & u=in.initial.execution.uav_motion;emit(f,std::array<double,4>{u.speed_mps,u.acceleration_mps2,u.angular_speed_radps,u.angular_acceleration_radps2});
  f<<",\"deck_motion\":";const auto & d=in.packet.deck_motion;emit(f,std::array<double,4>{d.speed_mps,d.acceleration_mps2,d.angular_speed_radps,d.angular_acceleration_radps2});
  f<<",\"thrust_error\":"<<in.thrust_error_n<<",\"rate_error\":"<<in.rate_error_radps<<",\"path\":[";
  for(int k=0;k<in.request.trajectory.nodes.size()-1;++k){if(k){f<<',';}emit(f,lower->path[k]);}f<<"],\"terminal\":";emit(f,lower->terminal);f<<"}\n";
  ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->warm_start_accepted);
  EXPECT_EQ(binder.diagnostics()->attempts.front().initialization,"FIXED_STEP_NOMINAL_RESET_COLD");
  EXPECT_FALSE(binder.diagnostics()->candidate);
  if(require_bound){ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;EXPECT_LE(result.elapsed_s,.05);}
}
class ColdGapFirst : public testing::TestWithParam<int> {};
TEST_P(ColdGapFirst, SameFrozenN20MustActuallyPassFullOuterAndCandidate50ms)
{cold_case(frozen_first_indices[GetParam()],true);}
INSTANTIATE_TEST_SUITE_P(AllFifteenOriginalFailures,ColdGapFirst,testing::Range(0,15));
class ColdGapAllRequests : public testing::TestWithParam<int> {};
TEST_P(ColdGapAllRequests, AllOriginalTwentyHorizonsRetained)
{cold_case(GetParam(),false);}
INSTANTIATE_TEST_SUITE_P(AllThreeHundredOriginalVariantRequests,ColdGapAllRequests,testing::Range(0,300));
TEST(ColdGapContract, ExplicitFlagCannotEnableOtherVariantsOrUnreservedInput)
{
  auto in=frozen_input(frozen_variant_requests[frozen_first_indices[0]]);in.use_cold_gap_reservation=true;
  for(int kind=0;kind<3;++kind){auto bad=in;if(kind==0){bad.request.variant=TerminalNmpcVariant::kFull;}
    if(kind==1){bad.reserve_constraint_margins=false;bad.extrapolate_reservation_increments=false;bad.use_fixed_step_validated_refinement=false;}
    if(kind==2){bad.request.initial_node_index=1;}
    ContactTerminalCandidate binder(window_test::synthetic_epoch());EXPECT_EQ(binder.evaluate(bad).status,ContactTerminalStatus::kInvalidInput);EXPECT_FALSE(binder.diagnostics());}
  EXPECT_FALSE(ContactCandidateReservation::cold_gap_seed(in.request,in.packet,in.initial.execution,-1,in.rate_error_radps));
  auto empty=in.packet;empty.points.clear();EXPECT_FALSE(ContactCandidateReservation::cold_gap_seed(in.request,empty,in.initial.execution,in.thrust_error_n,in.rate_error_radps));
}
TEST(ColdGapContract, FailureClearsHistoryBeforeNextExplicitColdSolve)
{
  auto in=frozen_input(frozen_variant_requests[frozen_first_indices[0]]);in.use_cold_gap_reservation=true;
  ContactTerminalCandidate binder(window_test::synthetic_epoch());ASSERT_EQ(binder.evaluate(in).status,ContactTerminalStatus::kBound);
  auto invalid=in;invalid.request.request_sequence+=1;invalid.request.x0.orientation_body_frd_to_ned={0,0,0,0};
  EXPECT_EQ(binder.evaluate(invalid).status,ContactTerminalStatus::kInvalidInput);EXPECT_FALSE(binder.diagnostics());
  in.request.request_sequence+=2;ASSERT_EQ(binder.evaluate(in).status,ContactTerminalStatus::kBound);
  ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->warm_start_accepted);EXPECT_EQ(binder.diagnostics()->attempts.front().initialization,"FIXED_STEP_NOMINAL_RESET_COLD");
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
