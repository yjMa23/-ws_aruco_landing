// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_variant_reservation_offline/contact_variant_reservation_test.cpp"
namespace aruco_precision_landing_cpp
{
namespace
{
class HeldPredictionColdReservation : public testing::TestWithParam<int> {};
TEST_P(HeldPredictionColdReservation, OriginalFirstRequestAndIndependentOuterEvidence)
{
  const auto & row=frozen_variant_requests.at(GetParam());auto in=frozen_input(row);
  in.use_cold_gap_reservation=row.variant==1;
#ifdef CONTACT_HELD_PREDICTION_SEED
  if(row.variant==2){in.use_cold_gap_reservation=true;}
#endif
  ASSERT_FALSE(std::filesystem::exists(row.stem+"_request.json"));
  if(in.use_cold_gap_reservation){
    const auto lower=ContactCandidateReservation::cold_gap_seed(in.request,in.packet,in.initial.execution,in.thrust_error_n,in.rate_error_radps);
    ASSERT_TRUE(lower);std::ofstream f(row.stem+"_seed.json");f<<std::setprecision(17);
    const auto & u=in.initial.execution.uav;const auto & m=in.initial.execution.uav_motion;const auto & d=in.packet.deck_motion;
    f<<"{\"uav\":";emit(f,std::array<double,4>{u.position_m,u.velocity_mps,u.orientation_rad,u.angular_velocity_radps});
    f<<",\"uav_motion\":";emit(f,std::array<double,4>{m.speed_mps,m.acceleration_mps2,m.angular_speed_radps,m.angular_acceleration_radps2});
    f<<",\"deck_motion\":";emit(f,std::array<double,4>{d.speed_mps,d.acceleration_mps2,d.angular_speed_radps,d.angular_acceleration_radps2});
    f<<",\"thrust_error\":"<<in.thrust_error_n<<",\"rate_error\":"<<in.rate_error_radps<<",\"path\":[";
    const int n=TerminalNmpcSolver::active_horizon_steps(in.request);
    for(int k=0;k<n;++k){if(k){f<<',';}emit(f,lower->path[k]);}
    f<<"],\"terminal\":";emit(f,lower->terminal);f<<"}\n";
  }
  ContactTerminalCandidate binder(in.request.expected_epoch);const auto result=binder.evaluate(in);save(row,in,binder,result);
  ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->candidate);
#ifdef CONTACT_HELD_PREDICTION_SEED
  if(row.variant==2){
    ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<result.reason;
    EXPECT_LE(result.elapsed_s,.05);
    ASSERT_FALSE(binder.diagnostics()->attempts.empty());
    EXPECT_EQ(binder.diagnostics()->attempts.front().initialization,"FIXED_STEP_NOMINAL_RESET_COLD");
  }
#endif
}
INSTANTIATE_TEST_SUITE_P(AllOriginalFifteen,HeldPredictionColdReservation,testing::Range(0,15));
TEST(HeldPredictionColdContract, UnsupportedVariantsOffsetAndUnreservedInputsHaveNoBackend)
{
  auto in=frozen_input(frozen_variant_requests.at(5));in.use_cold_gap_reservation=true;
  for(int kind=0;kind<4;++kind){auto bad=in;
    if(kind==0){bad.request.variant=TerminalNmpcVariant::kFull;}
    if(kind==1){bad.request.variant=TerminalNmpcVariant::kNoTerminalAttitude;}
    if(kind==2){bad.request.initial_node_index=1;}
    if(kind==3){bad.reserve_constraint_margins=false;bad.extrapolate_reservation_increments=false;bad.use_fixed_step_validated_refinement=false;}
    ContactTerminalCandidate binder(bad.request.expected_epoch);
    EXPECT_EQ(binder.evaluate(bad).status,ContactTerminalStatus::kInvalidInput);EXPECT_FALSE(binder.diagnostics());
  }
  EXPECT_FALSE(ContactCandidateReservation::cold_gap_seed(in.request,in.packet,in.initial.execution,-1.,in.rate_error_radps));
  in.packet.points.front().error.angular_velocity_ned_radps=-1.;
  EXPECT_FALSE(ContactCandidateReservation::cold_gap_seed(in.request,in.packet,in.initial.execution,in.thrust_error_n,in.rate_error_radps));
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
