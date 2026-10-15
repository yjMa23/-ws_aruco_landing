// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "../contact_cold_gap_offline/contact_cold_gap_test.cpp"
#include "frozen_closed_requests.hpp"
namespace aruco_precision_landing_cpp
{
namespace
{
class ActualClosedLoop : public testing::TestWithParam<int> {};
TEST_P(ActualClosedLoop, SameActualFeedbackAndDonorChainMustQualify)
{
  ContactTerminalCandidate binder(window_test::synthetic_epoch());
  for(int k=0;k<4;++k){const auto & row=frozen_closed_requests[4*GetParam()+k];auto in=frozen_input(row);in.use_cold_gap_reservation=true;
    ASSERT_FALSE(std::filesystem::exists(row.stem+"_request.json"));const auto result=binder.evaluate(in);save(row,in,binder,result);
    ASSERT_TRUE(binder.diagnostics());EXPECT_FALSE(binder.diagnostics()->candidate);
    ASSERT_EQ(result.status,ContactTerminalStatus::kBound)<<row.stem<<": "<<result.reason;EXPECT_LE(result.elapsed_s,.05);
    if(k==3){EXPECT_EQ(binder.diagnostics()->attempts.front().initialization,"FIXED_STEP_NOMINAL_RESIZED_SHIFTED_PRIMAL");}
  }
}
INSTANTIATE_TEST_SUITE_P(AllFiveActualN17Failures,ActualClosedLoop,testing::Range(0,5));
}  // namespace
}  // namespace aruco_precision_landing_cpp
