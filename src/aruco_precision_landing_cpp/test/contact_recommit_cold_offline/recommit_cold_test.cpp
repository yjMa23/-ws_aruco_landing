// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "terminal_nmpc_snapshot.hpp"
using namespace aruco_precision_landing_cpp;
#include "frozen_cold_requests.hpp"

TEST(RecommitCold, SameOriginalRequestsKeepBothExistingColdStrategiesAndAllFailures)
{
  auto rows=frozen_cold_requests();ASSERT_EQ(rows.size(),20U);
  for (const auto & row:rows) {
    std::string reason;ASSERT_TRUE(TerminalNmpcSolver::validate_request(row.request,&reason))<<row.stem<<' '<<reason;
    for (int j=0;j<33;++j) {EXPECT_DOUBLE_EQ(TerminalNominalModel::pack_parameters(row.request.parameters)[j],frozen_cold_physical[j]);}
    for (bool fixed:{true,false}) {
      const std::string stem=(fixed?"fixed_":"merit_")+row.stem;
      ASSERT_FALSE(std::filesystem::exists(stem+"_result.json"));TerminalNmpcSolver solver;
      const auto result=solver.solve(row.request,fixed);
      terminal_nmpc_replay::Snapshot snapshot;snapshot.request=row.request; snapshot.initialization_available=false;
      terminal_nmpc_replay::write_snapshot_json(stem+"_request.json",snapshot);
      terminal_nmpc_replay::write_result_json(stem+"_result.json",result);
      ASSERT_TRUE(result.solver_called);ASSERT_FALSE(result.attempts.empty());
      EXPECT_EQ(result.attempts.front().initialization,fixed?"FIXED_STEP_NOMINAL_RESET_COLD":"RESET_COLD");
      EXPECT_FALSE(result.warm_start_accepted);
      if (!result.candidate) {EXPECT_NE(result.semantic_status,TerminalSolveStatus::kValidatedCandidate);}
      if (fixed) {
        EXPECT_EQ(result.attempts.front().raw_status,4)<<row.stem;
        ASSERT_EQ(result.attempts.size(),2U);EXPECT_EQ(result.attempts.back().initialization,"FIXED_STEP_NOMINAL_RESET_BRAKING_COLD");
        EXPECT_EQ(result.raw_backend_status,0)<<row.stem;EXPECT_EQ(result.semantic_status,TerminalSolveStatus::kValidatedCandidate);EXPECT_TRUE(result.candidate);
        EXPECT_LE(result.elapsed_s,.05)<<row.stem;
      } else {EXPECT_EQ(result.raw_backend_status,4);EXPECT_FALSE(result.candidate);}
    }
  }
}

TEST(RecommitColdBoundary, SingleAttemptAndFailedInputNeverReuseBrakingOrFailedPrimal)
{
  const auto row=frozen_cold_requests().front();TerminalNmpcSolver solver;
  const auto good=solver.solve(row.request,true);ASSERT_TRUE(good.candidate);
  auto invalid=row.request;invalid.request_sequence+=1;invalid.x0.orientation_body_frd_to_ned={0.,0.,0.,0.};
  const auto bad=solver.solve(invalid,true);EXPECT_EQ(bad.semantic_status,TerminalSolveStatus::kInvalidInput);
  EXPECT_FALSE(bad.candidate);EXPECT_FALSE(bad.solver_called);
  auto next=row.request;next.request_sequence+=2;
  const auto once=solver.diagnose_once(next,TerminalDiagnosticInitialization::kResetCold);
  ASSERT_EQ(once.attempts.size(),1U);EXPECT_EQ(once.raw_backend_status,4);EXPECT_FALSE(once.candidate);
  EXPECT_EQ(once.attempts.front().initialization,"RESET_COLD");EXPECT_FALSE(once.warm_start_accepted);
  next.fixed_terminal_time_s=next.request_time_s+.05;
  const auto one=solver.solve(next,true);EXPECT_LE(one.attempts.size(),1U);
  for (const auto & attempt:one.attempts) {EXPECT_NE(attempt.initialization,"FIXED_STEP_NOMINAL_RESET_BRAKING_COLD");}
}

TEST(RecommitColdBoundary, ZeroOrderHoldBrakingSeedCannotReadIgnoredFutureNodes)
{
  auto original=frozen_cold_requests().back().request;
  original.variant=TerminalNmpcVariant::kZeroOrderHoldPrediction;
  auto future=original;
  for (std::size_t j=1;j<future.trajectory.nodes.size();++j) {
    future.trajectory.nodes[j].position_ned_m+=Eigen::Vector3d(.5,-.3,.7);
    future.trajectory.nodes[j].velocity_ned_mps+=Eigen::Vector3d(.3,.2,-.1);
  }
  TerminalNmpcSolver first,second;const auto a=first.solve(original,true),b=second.solve(future,true);
  ASSERT_EQ(a.attempts.size(),2U);ASSERT_EQ(b.attempts.size(),2U);
  EXPECT_EQ(a.attempts.back().initialization,"FIXED_STEP_NOMINAL_RESET_BRAKING_COLD");
  for (int k=0;k<=a.active_steps;++k) {
    EXPECT_EQ(a.attempts.back().initial.z[k],b.attempts.back().initial.z[k]);
    EXPECT_EQ(a.attempts.back().initial.submitted_runtime_parameters[k],b.attempts.back().initial.submitted_runtime_parameters[k]);
  }
  for (int k=0;k<a.active_steps;++k) {EXPECT_EQ(a.attempts.back().initial.u[k],b.attempts.back().initial.u[k]);}
}
