// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "strict_plant.hpp"
#include "runtime_mode.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>
#include <unistd.h>

using namespace aruco_precision_landing_cpp;
namespace observed=aruco_precision_landing_cpp::observed_static_offline;
namespace
{
TEST(ObservedStrictPlant,OnlyExplicitDiagnosticCanBypassOriginalDeadlines)
{
  const char * original=std::getenv("CONTACT_OBSERVED_STATIC_MODE");
  const std::optional<std::string> saved=original?std::make_optional(std::string(original)):std::nullopt;
  ::unsetenv("CONTACT_OBSERVED_STATIC_MODE");EXPECT_FALSE(observed::diagnostic_mode());
  for(const char * mode:{"strict","unknown",""}) {
    ::setenv("CONTACT_OBSERVED_STATIC_MODE",mode,1);EXPECT_FALSE(observed::diagnostic_mode());
  }
  ::setenv("CONTACT_OBSERVED_STATIC_MODE","diagnostic",1);EXPECT_TRUE(observed::diagnostic_mode());
  if(saved){::setenv("CONTACT_OBSERVED_STATIC_MODE",saved->c_str(),1);}else{::unsetenv("CONTACT_OBSERVED_STATIC_MODE");}
}
struct Fixture
{
  TerminalNominalParameters model=TerminalNominalModel::synthetic_development_parameters();
  observed::StrictSnapshot initial;
  std::filesystem::path directory;
  std::unique_ptr<actual_contact::Trace> trace;
  std::unique_ptr<observed::StrictPlant> plant;
  explicit Fixture(double end=1000.3,bool different_old=false,bool hover=false)
  {
    const char * root=std::getenv("CONTACT_OBSERVED_STATIC_STRICT_TEST_ROOT");
    if(!root) {throw std::runtime_error("strict test output root required");}
    directory=std::filesystem::path(root)/("case_"+std::to_string(::getpid())+"_"+
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(directory);
    initial.state.position_com_ned_m={0.,0.,-5.};
    initial.state.velocity_com_ned_mps={hover?0.:.2,0.,0.};
    initial.cache={model.mass_kg*model.gravity_mps2,Eigen::Vector3d::Zero()};
    initial.old=initial.cache;if(different_old){initial.old.collective_thrust_n-=.01;}
    initial.time=1000.;initial.cache_time=999.996;
    initial.adopted=1;initial.producer="POSITION";
    trace=std::make_unique<actual_contact::Trace>((directory/"actual").string(),initial.state,
      model,TerminalSyntheticDeckParameters{},20260923,initial.cache,initial.old,
      initial.cache_time,initial.adopted);
    plant=std::make_unique<observed::StrictPlant>(*trace,initial,model,end);
  }
};
TEST(ObservedStrictPlant, DoesNotAdvanceBeforeStartAndKeepsExactHistoricalGrid)
{
  Fixture f;std::this_thread::sleep_for(std::chrono::milliseconds(15));
  EXPECT_DOUBLE_EQ(f.plant->snapshot().time,1000.);
  f.plant->start();ASSERT_TRUE(f.plant->wait_until(1000.05));
  const auto sample=f.plant->sample(1000.05);
  EXPECT_DOUBLE_EQ(sample.time,1000.05);
  EXPECT_NEAR(sample.state.position_com_ned_m.x(),.01,1e-11);
  EXPECT_EQ(TerminalNominalModel::pack_control(sample.cache),
    TerminalNominalModel::pack_control(f.initial.cache));
  EXPECT_THROW(f.plant->sample(1000.051),std::invalid_argument);
  f.plant->stop();const auto stopped=f.plant->snapshot();EXPECT_TRUE(stopped.stopped);
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  EXPECT_GT(f.plant->wall_time(),stopped.wall_time);
  EXPECT_DOUBLE_EQ(f.plant->snapshot().time,stopped.time);
  EXPECT_GT(f.plant->snapshot().physics_lag_s,0.);
  f.plant->finish("LOCAL_TEST",0);
  EXPECT_GT(std::filesystem::file_size(f.directory/"actual_contact_steps.jsonl"),0U);
}
TEST(ObservedStrictPlant, DelayedSixtyMillisecondResultCannotResetActualCache)
{
  Fixture f;f.plant->start();const auto requested=f.plant->snapshot();
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  auto candidate=requested.cache;candidate.collective_thrust_n+=.01;
  const auto result=f.plant->commit(candidate,requested,1000.05,1000.05,"POSITION");
  EXPECT_FALSE(result.accepted);EXPECT_EQ(result.reason,"STRICT_COMMIT_DEADLINE");
  EXPECT_GE(result.actual.time,1000.06);EXPECT_EQ(result.actual.adopted,requested.adopted);
  EXPECT_DOUBLE_EQ(result.actual.cache_time,requested.cache_time);
  EXPECT_EQ(TerminalNominalModel::pack_control(result.actual.cache),
    TerminalNominalModel::pack_control(requested.cache));
  EXPECT_GT(result.actual.state.position_com_ned_m.x(),requested.state.position_com_ned_m.x());
}
TEST(ObservedStrictPlant, CannotAdoptBeforeActualWallStateIsProven)
{
  Fixture f;f.plant->start();const auto requested=f.plant->snapshot();
  auto candidate=requested.cache;candidate.collective_thrust_n+=.01;
  const auto rejected=f.plant->commit(candidate,requested,1000.05,1000.05,"POSITION");
  ASSERT_FALSE(rejected.accepted);
  EXPECT_EQ(rejected.reason,"STRICT_ADOPTION_STATE_UNPROVEN_AT_WALL");
  EXPECT_LT(rejected.actual.time,rejected.gate_wall_time);
  EXPECT_FALSE(rejected.actual.stopped);EXPECT_TRUE(rejected.actual.failure.empty());
  EXPECT_EQ(rejected.actual.adopted,requested.adopted);
  EXPECT_DOUBLE_EQ(rejected.actual.cache_time,requested.cache_time);
  EXPECT_EQ(TerminalNominalModel::pack_control(rejected.actual.old),
    TerminalNominalModel::pack_control(requested.old));
  EXPECT_EQ(TerminalNominalModel::pack_control(rejected.actual.cache),
    TerminalNominalModel::pack_control(requested.cache));
  auto wrong_identity=requested;++wrong_identity.adopted;
  const auto stale=f.plant->commit(candidate,wrong_identity,1000.05,1000.05,"POSITION");
  EXPECT_FALSE(stale.accepted);EXPECT_EQ(stale.reason,"STRICT_COMMIT_PREVIOUS_IDENTITY");
  const auto current=f.plant->snapshot();auto invalid=current.cache;
  invalid.collective_thrust_n+=3.;
  const auto limited=f.plant->commit(invalid,current,1000.05,1000.05,"POSITION");
  EXPECT_FALSE(limited.accepted);EXPECT_EQ(limited.reason,"STRICT_COMMIT_CONTROL_LIMIT");
  EXPECT_EQ(TerminalNominalModel::pack_control(limited.actual.cache),
    TerminalNominalModel::pack_control(requested.cache));
  ASSERT_TRUE(f.plant->wait_until(1000.01));
  EXPECT_GT(f.plant->snapshot().state.position_com_ned_m.x(),requested.state.position_com_ned_m.x());
}
TEST(ObservedStrictPlant, TerminalRequiresCurrentStateInsideOriginalExecutionBall)
{
  Fixture f;f.plant->start();const auto requested=f.plant->snapshot();
  observed::StrictExecutionBall ball{requested.state,requested.omega,{.0001,.0001,.0001,.0001}};
  ball.state.position_com_ned_m.x()-=.01;
  const auto rejected=f.plant->commit(requested.cache,requested,1000.05,1000.05,"TERMINAL",ball);
  EXPECT_FALSE(rejected.accepted);EXPECT_EQ(rejected.reason,"STRICT_COMMIT_EXECUTION_BALL");
  const auto missing=f.plant->commit(requested.cache,requested,1000.05,1000.05,"TERMINAL");
  EXPECT_FALSE(missing.accepted);EXPECT_EQ(missing.reason,"STRICT_COMMIT_EXECUTION_BALL");
}
TEST(ObservedStrictPlant, CaptureFixesOneSecondEndAndCannotBeChanged)
{
  Fixture f;f.plant->capture(1000.05);f.plant->capture(1000.05);
  EXPECT_THROW(f.plant->capture(1000.06),std::runtime_error);
  Fixture short_run(1002.);short_run.plant->capture(1000.05);short_run.plant->start();
  EXPECT_TRUE(short_run.plant->wait_until(1001.05));
  EXPECT_DOUBLE_EQ(short_run.plant->snapshot().time,1001.05);
  EXPECT_TRUE(short_run.plant->snapshot().stopped);
}
TEST(ObservedStrictPlant, ActualHoldBoundaryRefreshesOldBeforeHistoricalSample)
{
  Fixture f(1000.3,true);f.plant->start();const auto requested=f.plant->snapshot();
  ASSERT_NE(TerminalNominalModel::pack_control(requested.old),
    TerminalNominalModel::pack_control(requested.cache));
  ASSERT_TRUE(f.plant->wait_until(1000.05));const auto sample=f.plant->sample(1000.05);
  EXPECT_EQ(TerminalNominalModel::pack_control(sample.old),
    TerminalNominalModel::pack_control(sample.cache));
  const auto stale=f.plant->commit(requested.cache,requested,1000.1,1000.1,"POSITION");
  EXPECT_FALSE(stale.accepted);EXPECT_EQ(stale.reason,"STRICT_COMMIT_PREVIOUS_IDENTITY");
}
TEST(ObservedStrictPlant, TraceExceptionStopsThreadAndPreservesFailureWithoutReset)
{
  Fixture f;auto changed=f.initial;changed.state.position_com_ned_m.x()=1.;
  f.plant=std::make_unique<observed::StrictPlant>(*f.trace,changed,f.model,1000.3);
  f.plant->start();EXPECT_FALSE(f.plant->wait_until(1000.01));
  const auto stopped=f.plant->snapshot();EXPECT_TRUE(stopped.stopped);
  EXPECT_EQ(stopped.failure,"actual contact state mirror reset");
  EXPECT_DOUBLE_EQ(stopped.time,1000.);
  EXPECT_EQ(TerminalNominalModel::pack_state(stopped.state),TerminalNominalModel::pack_state(changed.state));
}
TEST(ObservedStrictPlant, ProposedExactAnchorRejectsStaleHoverWithoutChangingCache)
{
  Fixture f(1000.3,false,true);f.plant->start();const auto requested=f.plant->snapshot();
  observed::StrictExecutionBall ball{requested.state,requested.omega,{.0001,.0001,.0001,.0001},requested.time};
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  const auto result=f.plant->commit(requested.cache,requested,1000.05,1000.05,"NATIVE_POSITION",ball);
  EXPECT_FALSE(result.accepted);EXPECT_EQ(result.reason,"STRICT_COMMIT_PLAN_ANCHOR_STALE");
  EXPECT_NEAR((result.actual.state.position_com_ned_m-requested.state.position_com_ned_m).norm(),0.,1e-12);
  EXPECT_EQ(result.actual.adopted,requested.adopted);EXPECT_DOUBLE_EQ(result.actual.cache_time,requested.cache_time);
  EXPECT_EQ(TerminalNominalModel::pack_control(result.actual.cache),TerminalNominalModel::pack_control(requested.cache));
  EXPECT_EQ(TerminalNominalModel::pack_control(result.actual.old),TerminalNominalModel::pack_control(requested.old));
}
TEST(ObservedStrictPlant, InvalidExactAnchorFailsClosed)
{
  for(double anchor:{NAN,INFINITY}) {
    Fixture f;f.plant->start();const auto requested=f.plant->snapshot();
    observed::StrictExecutionBall ball{requested.state,requested.omega,{1.,1.,1.,1.},anchor};
    const auto result=f.plant->commit(requested.cache,requested,1000.05,1000.05,"NATIVE_POSITION",ball);
    EXPECT_FALSE(result.accepted);EXPECT_EQ(result.reason,"STRICT_COMMIT_PLAN_ANCHOR_STALE");
    EXPECT_EQ(result.actual.adopted,requested.adopted);
    EXPECT_EQ(TerminalNominalModel::pack_control(result.actual.cache),TerminalNominalModel::pack_control(requested.cache));
  }
}
TEST(ObservedStrictPlant, EmptyExactAnchorPreservesOriginalWallStateRejection)
{
  Fixture f;f.plant->start();const auto requested=f.plant->snapshot();
  observed::StrictExecutionBall ball{requested.state,requested.omega,{1.,1.,1.,1.}};
  EXPECT_FALSE(ball.exact_anchor_time.has_value());
  const auto result=f.plant->commit(requested.cache,requested,1000.05,1000.05,"NATIVE_POSITION",ball);
  EXPECT_FALSE(result.accepted);EXPECT_EQ(result.reason,"STRICT_ADOPTION_STATE_UNPROVEN_AT_WALL");
  EXPECT_EQ(result.actual.adopted,requested.adopted);
}
TEST(ObservedStrictPlant, ExactAnchorRejectsMismatchedRequestedTimeWithoutChangingCache)
{
  Fixture f(1000.3,false,true);f.plant->start();auto requested=f.plant->snapshot();
  observed::StrictExecutionBall ball{requested.state,requested.omega,{.0001,.0001,.0001,.0001},requested.time};
  requested.time-=.05;
  const auto result=f.plant->commit(requested.cache,requested,1000.05,1000.05,"NATIVE_POSITION",ball);
  EXPECT_FALSE(result.accepted);EXPECT_EQ(result.reason,"STRICT_COMMIT_PLAN_ANCHOR_STALE");
  EXPECT_EQ(result.actual.adopted,requested.adopted);EXPECT_DOUBLE_EQ(result.actual.cache_time,requested.cache_time);
  EXPECT_EQ(TerminalNominalModel::pack_control(result.actual.cache),TerminalNominalModel::pack_control(requested.cache));
  EXPECT_EQ(TerminalNominalModel::pack_control(result.actual.old),TerminalNominalModel::pack_control(requested.old));
}
}  // namespace
