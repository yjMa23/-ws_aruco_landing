// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0
#include "cost.hpp"
#include <gtest/gtest.h>
#include <cerrno>
#include <cfenv>
#include <cmath>
#include <xmmintrin.h>
namespace d=aruco_precision_landing_cpp::causal_cost_diagnostic;
namespace
{
struct Restore {std::fenv_t env{};int error=errno;Restore() {std::fegetenv(&env);}~Restore() {std::fesetenv(&env);errno=error;}};
struct Backend {double prepare_s=.01,solve_s=.02,certify_s=.03,total_s=.1;};
struct Fallback {bool backend_attempted=true;Backend backend;};
struct Result {bool cached=false;double total_s=.125;Fallback fallback;};
}
TEST(CausalCost,ExactIntegerNanosecondsRespectBinary64AndSubnanosecondBounds)
{
  d::reset();EXPECT_EQ(d::nanoseconds(0.),0U);EXPECT_EQ(d::nanoseconds(-0.),0U);EXPECT_EQ(d::nanoseconds(.125),125000000U);EXPECT_EQ(d::nanoseconds(.3),299999999U);EXPECT_EQ(d::nanoseconds(std::numeric_limits<double>::denorm_min()),0U);EXPECT_FALSE(d::state.invalid);
}
TEST(CausalCost,InvalidSecondsAndOverflowRejectWithoutThrowing)
{
  for(double value:std::array<double,5>{{-1.,NAN,INFINITY,-INFINITY,std::numeric_limits<double>::max()}}) {d::reset();EXPECT_EQ(d::nanoseconds(value),0U);EXPECT_TRUE(d::state.invalid);}
}
TEST(CausalCost,MeasurementPreservesAllRoundingFlagsCsrAndErrno)
{
  Restore restore;
  for(int mode:{FE_TONEAREST,FE_UPWARD,FE_DOWNWARD,FE_TOWARDZERO}) {ASSERT_EQ(std::fesetround(mode),0);std::feraiseexcept(FE_INVALID|FE_INEXACT);_mm_setcsr(_mm_getcsr()|2U);errno=EDOM;const auto csr=_mm_getcsr();const auto flags=std::fetestexcept(FE_ALL_EXCEPT);
    d::reset();{d::Scope scope(d::Certificate);d::support(true,Result{});}(void)d::snapshot();EXPECT_EQ(std::fegetround(),mode);EXPECT_EQ(_mm_getcsr(),csr);EXPECT_EQ(std::fetestexcept(FE_ALL_EXCEPT),flags);EXPECT_EQ(errno,EDOM);}
}
TEST(CausalCost,NestedScopesRetainCoverageAndPropagateOriginalExceptions)
{
  d::reset();try {d::Scope outer(d::Callback);{d::Scope inner(d::EventEmit);throw 42;}}catch(int value) {EXPECT_EQ(value,42);}
  EXPECT_EQ(d::state.stages[d::Callback].calls,1U);EXPECT_EQ(d::state.stages[d::EventEmit].calls,1U);EXPECT_EQ(d::state.stages[d::Callback].exceptions,1U);EXPECT_EQ(d::state.stages[d::EventEmit].exceptions,1U);EXPECT_GE(d::state.stages[d::Callback].wall_ns,d::state.stages[d::EventEmit].wall_ns);EXPECT_FALSE(d::state.invalid);
}
TEST(CausalCost,PredictionPhaseRestoresAcrossNormalAndExceptionalExit)
{
  d::reset();d::support(false,Result{});try {d::Prediction phase;d::support(true,Result{});throw 7;}catch(int) {}
  EXPECT_FALSE(d::state.prediction);EXPECT_EQ(d::state.supports[0].calls,1U);EXPECT_EQ(d::state.supports[3].calls,1U);EXPECT_EQ(d::state.supports[0].native,1U);EXPECT_EQ(d::state.supports[0].total_ns,125000000U);EXPECT_EQ(d::state.supports[0].native_total_ns,100000000U);
}
TEST(CausalCost,CachedWithoutBackendDoesNotInventNativeWork)
{
  d::reset();Result r;r.cached=true;r.fallback.backend_attempted=false;{d::Prediction phase;d::support(false,r);}const auto & s=d::state.supports[1];EXPECT_EQ(s.calls,1U);EXPECT_EQ(s.cached,1U);EXPECT_EQ(s.native,0U);EXPECT_EQ(s.native_total_ns,0U);EXPECT_FALSE(d::state.invalid);
}
TEST(CausalCost,CounterOverflowAndInvalidStageRevokeOnlyDiagnosticValidity)
{
  d::reset();std::uint64_t value=std::numeric_limits<std::uint64_t>::max();d::add(value,1);EXPECT_TRUE(d::state.invalid);EXPECT_EQ(value,std::numeric_limits<std::uint64_t>::max());d::reset();{d::Scope bad(static_cast<d::Stage>(-1));}EXPECT_TRUE(d::state.invalid);
}
TEST(CausalCost,SnapshotDoesNotClaimItsOwnOutputOrBuilderCostIsFree)
{
  d::reset();const auto value=d::snapshot();EXPECT_EQ(value["phase"],"after_original_computed_before_owner_frame_emit");EXPECT_TRUE(value["owner_frame_emit_after_snapshot_ns"].is_null());EXPECT_TRUE(value["unclassified_builder_prime_support_ns"].is_null());EXPECT_EQ(value["source_gate_pass"],false);EXPECT_EQ(value["supports"]["predict_current"]["total_error_bound_ns"],0);
}
