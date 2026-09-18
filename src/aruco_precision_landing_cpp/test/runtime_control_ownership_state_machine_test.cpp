#include <cmath>
#include <limits>
#include <type_traits>
#include "runtime_control_ownership_test_fixture.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
using namespace ownership_test;
using State = RuntimeControlOwnershipState;
using Mode = ObservedPx4ControlMode;
static_assert(!std::is_convertible<State, Mode>::value);
static_assert(!std::is_convertible<RequestedControlMode, Mode>::value);
static_assert(!std::is_convertible<ControlModeRequestResult, Mode>::value);
template<class T, class = void> struct has_command_payload : std::false_type {};
template<class T> struct has_command_payload<T, std::void_t<decltype(std::declval<T>().command)>> : std::true_type {};
static_assert(!has_command_payload<RuntimeControlContinuityResult>::value);
static_assert(!has_command_payload<RuntimeControlTransition>::value);

TEST(RuntimeControlOwnership, A_NormalPathRequiresQualifiedFirstCommandBeforeActive)
{
  Fixture f; f.confirmed();
  EXPECT_FALSE(f.sm.terminal_output_eligible());
  const auto result = f.sm.qualify_first_command(command(), reference(), f.at(10.10));
  ASSERT_TRUE(result.valid) << result.reason;
  EXPECT_TRUE(f.sm.terminal_output_eligible());
  std::vector<State> path{State::IDLE};
  for (const auto & event : f.sm.transitions()) {
    if (event.from != event.to) {path.push_back(event.to);}
    EXPECT_FALSE(event.reason.empty()); EXPECT_GT(event.clock.event_sequence, 0u);
  }
  EXPECT_EQ(path, (std::vector<State>{State::IDLE, State::APPROACH_CONTROL, State::TERMINAL_READY,
    State::HANDOVER_REQUESTED, State::HANDOVER_CONFIRMED, State::TERMINAL_CONTROL}));
  const auto & gates = f.sm.transitions().back().gates;
  for (auto value : {gates.configuration, gates.clock, gates.readiness, gates.ownership,
      gates.feedback, gates.vehicle_state, gates.heartbeat, gates.recovery_source,
      gates.previous_command, gates.continuity}) {EXPECT_EQ(value, RuntimeGateVerdict::PASS);}
}
TEST(RuntimeControlOwnership, B_IdleSkippingIllegalTransitionsAndLatchedTerminalStatesRejectReentry)
{
  Fixture f;
  EXPECT_FALSE(f.sm.request_handover(f.at(10.0))); EXPECT_EQ(f.sm.state(), State::IDLE);
  ASSERT_TRUE(f.sm.start_approach(f.at(10.1)));
  EXPECT_FALSE(f.sm.request_handover(f.at(10.2)));
  f.sm.abort("test abort", f.at(10.3));
  EXPECT_FALSE(f.sm.start_approach(f.at(10.4))); expect_aborted(f);
  f.sm.exit("local close", f.at(10.5));
  EXPECT_FALSE(f.sm.request_handover(f.at(10.6))); EXPECT_EQ(f.sm.state(), State::EXIT);
  EXPECT_FALSE(f.sm.terminal_output_eligible());
}
TEST(RuntimeControlOwnership, C_AcceptedRequestWithoutTargetFeedbackCannotConfirm)
{
  Fixture f; EXPECT_EQ(f.sm.observed_mode(), Mode::UNKNOWN); f.requested();
  ASSERT_TRUE(f.sm.record_request_result({f.sm.request_generation(), ControlModeRequestResult::ACCEPTED}, f.at(10.04)));
  EXPECT_EQ(f.sm.observed_mode(), Mode::POSITION);
  EXPECT_EQ(f.sm.state(), State::HANDOVER_REQUESTED); EXPECT_FALSE(f.sm.terminal_output_eligible());
}
TEST(RuntimeControlOwnership, D_RejectedUnknownOldWrongEpochAndWrongFlagsDoNotConfirm)
{
  Fixture rejected; rejected.requested();
  EXPECT_FALSE(rejected.sm.record_request_result({rejected.sm.request_generation(), ControlModeRequestResult::REJECTED}, rejected.at(10.04)));
  expect_aborted(rejected); EXPECT_EQ(rejected.sm.request_result(), ControlModeRequestResult::REJECTED);
  for (int mutation = 0; mutation < 3; ++mutation) {
    Fixture f; f.requested(); const auto c = f.at(10.06); auto fb = feedback(false, c);
    if (mutation == 0) {fb.control.flag_control_rates_enabled = fb.control.flag_control_allocation_enabled = false;}
    if (mutation == 1) {fb.control.timing.epoch = 8;}
    if (mutation == 2) {fb.control.flag_control_position_enabled = true;}
    f.sm.observe_feedback(fb, c);
    EXPECT_NE(f.sm.state(), State::HANDOVER_CONFIRMED); EXPECT_FALSE(f.sm.terminal_output_eligible());
  }
}
TEST(RuntimeControlOwnership, D_EqualTimestampStillRequiresStrictEventOrderAndPostRequestSource)
{
  Fixture f; f.requested(); auto c = f.at(10.06); auto fb = feedback(false, c);
  fb.status.timing.sample_time_s = fb.control.timing.sample_time_s = 10.03;
  EXPECT_FALSE(f.sm.observe_feedback(fb, c)); EXPECT_EQ(f.sm.state(), State::HANDOVER_REQUESTED);
  c = f.at(10.07); ASSERT_TRUE(f.sm.observe_feedback(feedback(false, c), c));
  EXPECT_EQ(f.sm.state(), State::HANDOVER_CONFIRMED);
}
TEST(RuntimeControlOwnership, E_HandoverTimeoutAndDuplicateRequestDoNotRefreshDeadline)
{
  Fixture f; f.requested(); const auto gen = f.sm.request_generation();
  EXPECT_FALSE(f.sm.request_handover(f.at(10.40))); EXPECT_EQ(f.sm.request_generation(), gen);
  f.sm.evaluate(f.at(10.64)); expect_aborted(f);
  EXPECT_EQ(f.sm.last_rejection_reason(), "handover timeout");
}
TEST(RuntimeControlOwnership, F_HeartbeatFreshCannotRefreshOldCommandCreationTime)
{
  auto t = synthetic_limits(); t.max_command_age_s = 0.2; Fixture f(t); f.active();
  const auto c = f.at(10.25); ASSERT_TRUE(f.sm.observe_heartbeat(signal(c), c));
  f.sm.evaluate(f.at(10.31)); expect_aborted(f);
  EXPECT_EQ(f.sm.last_rejection_reason(), "command creation stale");
}
TEST(RuntimeControlOwnership, G_SourceVehicleStateAndFeedbackHaveIndependentStaleness)
{
  struct Entry {double RuntimeControlThresholds::* member; const char * reason;};
  for (const auto & entry : {Entry{&RuntimeControlThresholds::max_source_age_s, "command source"},
      Entry{&RuntimeControlThresholds::max_command_age_s, "command creation"},
      Entry{&RuntimeControlThresholds::max_vehicle_state_age_s, "vehicle state"},
      Entry{&RuntimeControlThresholds::max_feedback_age_s, "feedback"},
      Entry{&RuntimeControlThresholds::max_heartbeat_age_s, "heartbeat"},
      Entry{&RuntimeControlThresholds::max_readiness_age_s, "readiness"},
      Entry{&RuntimeControlThresholds::max_recovery_source_age_s, "recovery source"},
      Entry{&RuntimeControlThresholds::max_attitude_age_s, "attitude reference"}})
  {
    auto t = synthetic_limits(); t.*(entry.member) = 0.2; Fixture f(t); f.active();
    ASSERT_TRUE(f.sm.terminal_output_eligible()); f.sm.evaluate(f.at(10.31)); expect_aborted(f);
    EXPECT_NE(f.sm.last_rejection_reason().find(entry.reason), std::string::npos);
  }
}
TEST(RuntimeControlOwnership, H_ThrustEachRateAttitudeAndTimestampGapAreIndependentFailures)
{
  for (int gate = 0; gate < 6; ++gate) {
    Fixture f; f.confirmed(); auto cmd = command(); auto ref = reference();
    if (gate == 0) {cmd.normalized_thrust = 0.8;}
    if (gate >= 1 && gate <= 3) {cmd.body_rate_frd_rad_s[gate - 1] = 0.7;}
    if (gate == 4) {ref.quaternion_wxyz = {std::cos(0.2), std::sin(0.2), 0, 0};}
    if (gate == 5) {cmd = command(10.11); ref = reference(10.11);}
    const auto r = f.sm.qualify_first_command(cmd, ref, f.at(gate == 5 ? 10.12 : 10.10));
    EXPECT_FALSE(r.valid); expect_aborted(f);
    if (gate == 0) {EXPECT_TRUE(r.thrust_jump);}
    if (gate >= 1 && gate <= 3) {EXPECT_TRUE(r.body_rate_jump[gate - 1]);}
    if (gate == 4) {EXPECT_TRUE(r.attitude_jump);}
    if (gate == 5) {EXPECT_TRUE(r.timestamp_gap);}
  }
}
TEST(RuntimeControlOwnership, I_NanInfInvalidQuaternionThresholdsAndMissingOldOutputReject)
{
  auto t = synthetic_limits(); t.max_body_rate_jump_rad_s[1] = kRuntimeUnset;
  Fixture invalid(t); EXPECT_FALSE(invalid.sm.start_approach(invalid.at(10.0)));
  Fixture missing; missing.ready(false); EXPECT_FALSE(missing.sm.request_handover(missing.at(10.03)));
  EXPECT_FALSE(missing.sm.terminal_output_eligible());
  Fixture bad; bad.confirmed(); auto ref = reference(); ref.quaternion_wxyz = {0, 0, 0, 0};
  EXPECT_FALSE(bad.sm.qualify_first_command(command(), ref, bad.at(10.1)).valid); expect_aborted(bad);
}
TEST(RuntimeControlOwnership, I_QuaternionSignEquivalenceDoesNotCreateFalseAttitudeJump)
{
  Fixture f; f.confirmed(); auto r = reference(); r.quaternion_wxyz = {-1, 0, 0, 0};
  auto result = f.sm.qualify_first_command(command(), r, f.at(10.10));
  EXPECT_TRUE(result.valid) << result.reason; EXPECT_FALSE(result.attitude_jump);
}
TEST(RuntimeControlOwnership, J_ClockRegressionResetZeroFutureAndWrongEpochReject)
{
  for (int mutation = 0; mutation < 7; ++mutation) {
    Fixture f; f.active(); auto c = f.at(10.11);
    if (mutation == 0) {c.now_s = 0.0;} if (mutation == 1) {c.now_s = 9.0;}
    if (mutation == 2) {c.epoch = 8;} if (mutation == 3) {c.event_sequence = 0;}
    if (mutation == 4) {c.reset = true;} if (mutation == 5) {c.now_s = kRuntimeUnset;}
    if (mutation == 6) {c.now_s = std::numeric_limits<double>::infinity();}
    f.sm.evaluate(c); expect_aborted(f); EXPECT_TRUE(f.sm.clock_fault_latched());
    EXPECT_EQ(f.sm.transitions().back().gates.clock, RuntimeGateVerdict::FAIL);
  }
}
TEST(RuntimeControlOwnership, K_ActiveModeOrOwnershipLossRevokesEligibility)
{
  Fixture mode; mode.active(); const auto c = mode.at(10.11);
  EXPECT_FALSE(mode.sm.observe_feedback(feedback(true, c), c)); expect_aborted(mode);
  Fixture owner; owner.active(); const auto d = owner.at(10.11); auto r = readiness(d);
  r.exclusive_owner_condition = false; EXPECT_FALSE(owner.sm.set_terminal_ready(r, d)); expect_aborted(owner);
}
TEST(RuntimeControlOwnership, L_IndependentRecoverySuccessMissingSourceAndTimeout)
{
  Fixture f; f.recovery_requested(); EXPECT_TRUE(f.sm.recovery_request_pending());
  auto c = f.at(10.13); ASSERT_TRUE(f.sm.observe_feedback(feedback(true, c), c));
  EXPECT_TRUE(f.sm.recovery_confirmed()); EXPECT_EQ(f.sm.state(), State::ABORT);
  ASSERT_TRUE(f.sm.acknowledge_recovery(f.at(10.14))); EXPECT_EQ(f.sm.state(), State::APPROACH_CONTROL);
  EXPECT_FALSE(f.sm.terminal_output_eligible());
  Fixture missing; missing.abort_active(); c = missing.at(10.12);
  EXPECT_FALSE(missing.sm.observe_recovery_source({}, c));
  EXPECT_FALSE(missing.sm.begin_recovery(missing.at(10.13))); expect_aborted(missing);
  Fixture timeout; timeout.recovery_requested(); timeout.sm.evaluate(timeout.at(10.93));
  expect_aborted(timeout); EXPECT_FALSE(timeout.sm.recovery_request_pending());
}
TEST(RuntimeControlOwnership, M_FailureLatchesUntilExplicitRecovery)
{
  Fixture f; f.recovery_requested();
  EXPECT_FALSE(f.sm.request_handover(f.at(10.13)));
  const auto c = f.at(10.14); ASSERT_TRUE(f.sm.observe_feedback(feedback(true, c), c));
  EXPECT_FALSE(f.sm.start_approach(f.at(10.15))); EXPECT_EQ(f.sm.state(), State::ABORT);
  EXPECT_EQ(f.sm.latched_failure_reason(), "synthetic solver failure");
  ASSERT_TRUE(f.sm.acknowledge_recovery(f.at(10.16)));
  EXPECT_TRUE(f.sm.latched_failure_reason().empty());
  EXPECT_FALSE(f.sm.request_handover(f.at(10.17)));  // Need new readiness and frozen anchor.
}
TEST(RuntimeControlOwnership, N_AllFailureFixturesKeepTerminalOutputIneligible)
{
  for (double value : {-0.01, 1.01, kRuntimeUnset, std::numeric_limits<double>::infinity()}) {
    Fixture f; f.confirmed(); auto cmd = command(); cmd.normalized_thrust = value;
    EXPECT_FALSE(f.sm.qualify_first_command(cmd, reference(), f.at(10.10)).valid); expect_aborted(f);
  }
}
TEST(RuntimeControlOwnership, DecoderSeparatesUnknownInvalidPositionBodyRateAndInconsistent)
{
  const RuntimeClock c{10.0, 7, 10, false}; const auto limits = synthetic_limits();
  EXPECT_EQ(decode_observed_px4_control_mode({}, c, limits), Mode::UNKNOWN);
  EXPECT_EQ(decode_observed_px4_control_mode(feedback(true, c), c, limits), Mode::POSITION);
  EXPECT_EQ(decode_observed_px4_control_mode(feedback(false, c), c, limits), Mode::BODY_RATE);
  auto bad = feedback(false, c); bad.control.flag_control_position_enabled = true;
  EXPECT_EQ(decode_observed_px4_control_mode(bad, c, limits), Mode::INCONSISTENT);
  bad = feedback(false, c); bad.control.timing.sample_time_s = 0;
  EXPECT_EQ(decode_observed_px4_control_mode(bad, c, limits), Mode::INVALID);
}

TEST(RuntimeOwnershipAdditional, EveryMandatoryNumericThresholdRejectsNonfinite)
{
  for (auto field : {&RuntimeControlThresholds::min_normalized_thrust,
      &RuntimeControlThresholds::max_normalized_thrust, &RuntimeControlThresholds::max_normalized_thrust_jump,
      &RuntimeControlThresholds::max_attitude_jump_rad, &RuntimeControlThresholds::quaternion_norm_tolerance,
      &RuntimeControlThresholds::max_attitude_command_gap_s, &RuntimeControlThresholds::max_command_timestamp_gap_s,
      &RuntimeControlThresholds::max_source_timestamp_gap_s, &RuntimeControlThresholds::max_source_age_s,
      &RuntimeControlThresholds::max_command_age_s, &RuntimeControlThresholds::max_attitude_age_s,
      &RuntimeControlThresholds::max_feedback_age_s, &RuntimeControlThresholds::max_feedback_pair_skew_s,
      &RuntimeControlThresholds::max_vehicle_state_age_s, &RuntimeControlThresholds::max_heartbeat_age_s,
      &RuntimeControlThresholds::max_readiness_age_s, &RuntimeControlThresholds::max_recovery_source_age_s,
      &RuntimeControlThresholds::handover_timeout_s, &RuntimeControlThresholds::recovery_timeout_s})
  {
    for (double invalid : {kRuntimeUnset, std::numeric_limits<double>::infinity(), -1.0}) {
      auto t = synthetic_limits(); t.*field = invalid; Fixture f(t);
      EXPECT_FALSE(f.sm.start_approach(f.at(10.0))); EXPECT_FALSE(f.sm.terminal_output_eligible());
    }
  }
  for (int axis = 0; axis < 3; ++axis) {
    auto t = synthetic_limits(); t.max_abs_body_rate_rad_s[axis] = kRuntimeUnset;
    Fixture f(t); EXPECT_FALSE(f.sm.start_approach(f.at(10.0)));
    t = synthetic_limits(); t.max_body_rate_jump_rad_s[axis] = -1;
    Fixture g(t); EXPECT_FALSE(g.sm.start_approach(g.at(10.0)));
  }
}
TEST(RuntimeOwnershipAdditional, ThresholdRangesAndEvidenceMustBeValid)
{
  for (int mutation = 0; mutation < 8; ++mutation) {
    auto t = synthetic_limits();
    if (mutation == 0) {t.evidence_source.clear();} if (mutation == 1) {t.max_normalized_thrust = 1.1;}
    if (mutation == 2) {t.min_normalized_thrust = 0.9; t.max_normalized_thrust = 0.8;}
    if (mutation == 3) {t.quaternion_norm_tolerance = 1.0;}
    if (mutation == 4) {t.quaternion_norm_tolerance = 0;}
    if (mutation == 5) {t.max_attitude_jump_rad = 4.0;}
    if (mutation == 6) {t.handover_timeout_s = 0;}
    if (mutation == 7) {t.max_abs_body_rate_rad_s[0] = 1e100;}
    Fixture f(t); EXPECT_FALSE(f.sm.start_approach(f.at(10.0)));
  }
}
TEST(RuntimeOwnershipAdditional, OnlyOffboardNavStateDoesNotProveBodyRateMode)
{
  const RuntimeClock c{10, 7, 1}; auto fb = feedback(false, c);
  fb.control.flag_control_rates_enabled = fb.control.flag_control_allocation_enabled = false;
  EXPECT_EQ(decode_observed_px4_control_mode(fb, c, synthetic_limits()), Mode::UNKNOWN);
}
TEST(RuntimeOwnershipAdditional, OtherRealControlLayersAreNotBodyRate)
{
  const RuntimeClock c{10, 7, 1}; auto fb = feedback(false, c);
  fb.control.flag_control_attitude_enabled = true;
  EXPECT_EQ(decode_observed_px4_control_mode(fb, c, synthetic_limits()), Mode::UNKNOWN);
  fb.control.flag_control_acceleration_enabled = true;
  EXPECT_EQ(decode_observed_px4_control_mode(fb, c, synthetic_limits()), Mode::UNKNOWN);
  fb.control.flag_control_velocity_enabled = fb.control.flag_control_altitude_enabled =
    fb.control.flag_control_climb_rate_enabled = true;
  EXPECT_EQ(decode_observed_px4_control_mode(fb, c, synthetic_limits()), Mode::UNKNOWN);
}
TEST(RuntimeOwnershipAdditional, FeedbackStatusAndControlHaveIndependentAges)
{
  const RuntimeClock c{10, 7, 10}; auto t = synthetic_limits(); t.max_feedback_age_s = 0.2;
  t.max_feedback_pair_skew_s = 1;
  for (bool status : {false, true}) {
    auto fb = feedback(false, c); (status ? fb.status.timing : fb.control.timing).sample_time_s = 9.7;
    EXPECT_EQ(decode_observed_px4_control_mode(fb, c, t), Mode::INVALID);
  }
}
TEST(RuntimeOwnershipAdditional, FeedbackPairSkewAndMessageVersionsAreValidated)
{
  const RuntimeClock c{10, 7, 10};
  for (int mutation = 0; mutation < 3; ++mutation) {
    auto fb = feedback(false, c);
    if (mutation == 0) {fb.status.timing.sample_time_s = 9.9;}
    if (mutation == 1) {fb.status.message_version = 3;}
    if (mutation == 2) {fb.control.message_version = 1;}
    EXPECT_EQ(decode_observed_px4_control_mode(fb, c, synthetic_limits()), Mode::INVALID);
  }
}
TEST(RuntimeOwnershipAdditional, ArmedNavAndFailsafeFeedbackLossRevokesActive)
{
  for (int mutation = 0; mutation < 5; ++mutation) {
    Fixture f; f.active(); const auto c = f.at(10.11); auto fb = feedback(false, c);
    if (mutation == 0) {fb.status.failsafe = true;}
    if (mutation == 1) {fb.status.arming_state = 1; fb.control.flag_armed = false;}
    if (mutation == 2) {fb.status.nav_state = 4;}
    if (mutation == 3) {fb.control.flag_control_manual_enabled = true;}
    if (mutation == 4) {fb.control.flag_control_termination_enabled = true;}
    EXPECT_FALSE(f.sm.observe_feedback(fb, c)); expect_aborted(f);
  }
}
TEST(RuntimeOwnershipAdditional, PreRequestSourceAndReceiptOrderCannotConfirm)
{
  for (int mutation = 0; mutation < 3; ++mutation) {
    Fixture f; f.requested(); const auto request_sequence = f.sequence;
    const auto c = f.at(10.06); auto fb = feedback(false, c);
    if (mutation == 0) {fb.status.timing.sample_time_s = fb.control.timing.sample_time_s = 10.02;}
    if (mutation == 1) {fb.status.timing.receive_sequence = request_sequence;}
    if (mutation == 2) {fb.control.timing.receive_sequence = request_sequence;}
    EXPECT_FALSE(f.sm.observe_feedback(fb, c)); EXPECT_EQ(f.sm.state(), State::HANDOVER_REQUESTED);
  }
}
TEST(RuntimeOwnershipAdditional, WrongRequestGenerationOrInvalidReportCannotConfirm)
{
  Fixture f; f.requested();
  EXPECT_FALSE(f.sm.record_request_result({99, ControlModeRequestResult::ACCEPTED}, f.at(10.04)));
  EXPECT_FALSE(f.sm.record_request_result({1, static_cast<ControlModeRequestResult>(99)}, f.at(10.041)));
  EXPECT_EQ(f.sm.request_result(), ControlModeRequestResult::PENDING);
  EXPECT_EQ(f.sm.observed_mode(), Mode::POSITION); EXPECT_EQ(f.sm.state(), State::HANDOVER_REQUESTED);
}
TEST(RuntimeOwnershipAdditional, FeedbackCanConfirmWithoutAnInventedBodyRateAck)
{
  Fixture f; f.requested(); const auto c = f.at(10.06);
  ASSERT_TRUE(f.sm.observe_feedback(feedback(false, c), c));
  EXPECT_EQ(f.sm.request_result(), ControlModeRequestResult::PENDING);
  EXPECT_EQ(f.sm.state(), State::HANDOVER_CONFIRMED); EXPECT_FALSE(f.sm.terminal_output_eligible());
}
TEST(RuntimeOwnershipAdditional, ValidFeedbackUpdateWhileActiveReturnsAccepted)
{
  Fixture f; f.active(); const auto c = f.at(10.11);
  EXPECT_TRUE(f.sm.observe_feedback(feedback(false, c), c)); EXPECT_TRUE(f.sm.terminal_output_eligible());
}
TEST(RuntimeOwnershipAdditional, HeartbeatEventCannotReviveAlreadyExpiredCommand)
{
  auto t = synthetic_limits(); t.max_command_age_s = 0.2; Fixture f(t); f.active();
  const auto c = f.at(10.31); EXPECT_FALSE(f.sm.observe_heartbeat(signal(c), c)); expect_aborted(f);
}
TEST(RuntimeOwnershipAdditional, NextCandidatePreservesOriginalSourceAge)
{
  auto t = synthetic_limits(); t.max_source_age_s = 0.25; Fixture f(t); f.active();
  auto cmd = command(10.18); cmd.source_time_s = 10.085;
  ASSERT_TRUE(f.sm.qualify_next_command(cmd, reference(10.18), f.at(10.19)).valid);
  f.sm.evaluate(f.at(10.34)); expect_aborted(f);
  EXPECT_EQ(f.sm.last_rejection_reason(), "command source stale");
}
TEST(RuntimeOwnershipAdditional, NextCandidateRejectsCreationReplayAndWrongGeneration)
{
  for (bool wrong_gen : {false, true}) {
    Fixture f; f.active(); auto cmd = command(wrong_gen ? 10.18 : 10.09);
    if (wrong_gen) {cmd.request_generation = 99;}
    EXPECT_FALSE(f.sm.qualify_next_command(cmd, reference(cmd.command_creation_time_s), f.at(10.19)).valid);
    expect_aborted(f);
  }
}
TEST(RuntimeOwnershipAdditional, ReferenceSemanticsAndBothEndpointAlignmentAreRequired)
{
  for (int mutation = 0; mutation < 4; ++mutation) {
    Fixture f; f.confirmed(); auto ref = reference();
    if (mutation == 0) {ref.semantics = AttitudeSemantics::MEASURED_BODY_FRD_TO_NED;}
    if (mutation == 1) {ref.semantics = AttitudeSemantics::UNKNOWN;}
    if (mutation == 2) {ref.sample_time_s = 10.05;}
    if (mutation == 3) {ref.valid = false;}
    EXPECT_FALSE(f.sm.qualify_first_command(command(), ref, f.at(10.10)).valid); expect_aborted(f);
  }
  Fixture old; old.ready(false); auto ref = reference(9.97);
  EXPECT_FALSE(old.sm.freeze_previous_command(command(10.0, 0), ref, old.at(10.006))); expect_aborted(old);
}
TEST(RuntimeOwnershipAdditional, FrozenReferenceIsACopyAndCannotBeReplacedAfterRequest)
{
  Fixture f; f.ready(false); auto old_ref = reference(10.0);
  ASSERT_TRUE(f.sm.freeze_previous_command(command(10.0, 0), old_ref, f.at(10.006)));
  old_ref.quaternion_wxyz = {0, 1, 0, 0};
  ASSERT_TRUE(f.sm.request_handover(f.at(10.03)));
  EXPECT_FALSE(f.sm.freeze_previous_command(command(10.0, 0), old_ref, f.at(10.04)));
  const auto c = f.at(10.06); ASSERT_TRUE(f.sm.observe_feedback(feedback(false, c), c));
  EXPECT_TRUE(f.sm.qualify_first_command(command(), reference(), f.at(10.10)).valid);
}
TEST(RuntimeOwnershipAdditional, SourceGapCannotBeHiddenBySmallCreationGap)
{
  Fixture f; f.ready(false); auto old = command(10, 0); old.source_time_s = 9.8;
  ASSERT_TRUE(f.sm.freeze_previous_command(old, reference(10), f.at(10.006)));
  ASSERT_TRUE(f.sm.request_handover(f.at(10.03)));
  const auto c = f.at(10.06); ASSERT_TRUE(f.sm.observe_feedback(feedback(false, c), c));
  const auto r = f.sm.qualify_first_command(command(), reference(), f.at(10.1));
  EXPECT_FALSE(r.valid); EXPECT_TRUE(r.timestamp_gap); expect_aborted(f);
}
TEST(RuntimeOwnershipAdditional, ExtremeAndNonfiniteQuaternionsFailClosed)
{
  for (double value : {0.0, 2.0, 1e308, kRuntimeUnset, std::numeric_limits<double>::infinity()}) {
    Fixture f; f.confirmed(); auto r = reference(); r.quaternion_wxyz = {value, 0, 0, 0};
    EXPECT_FALSE(f.sm.qualify_first_command(command(), r, f.at(10.1)).valid); expect_aborted(f);
  }
}
TEST(RuntimeOwnershipAdditional, EveryCommandComponentRejectsNaNInf)
{
  for (int component = 0; component < 4; ++component) {
    for (double value : {kRuntimeUnset, std::numeric_limits<double>::infinity()}) {
      Fixture f; f.confirmed(); auto cmd = command();
      if (component == 0) {cmd.normalized_thrust = value;} else {cmd.body_rate_frd_rad_s[component - 1] = value;}
      EXPECT_FALSE(f.sm.qualify_first_command(cmd, reference(), f.at(10.10)).valid); expect_aborted(f);
    }
  }
}
TEST(RuntimeOwnershipAdditional, CommandTimingEpochAndGenerationAreValidated)
{
  for (int mutation = 0; mutation < 9; ++mutation) {
    Fixture f; f.confirmed(); auto cmd = command();
    if (mutation == 0) {cmd.source_time_s = 0;}
    if (mutation == 1) {cmd.command_creation_time_s = 0;}
    if (mutation == 2) {cmd.command_creation_time_s = 11;}
    if (mutation == 3) {cmd.source_time_s = 10.095;}
    if (mutation == 4) {cmd.epoch = 8;}
    if (mutation == 5) {cmd.request_generation = 99;}
    if (mutation == 6) {cmd.evidence_source.clear();}
    if (mutation == 7) {cmd.source_time_s = 9.99;}
    if (mutation == 8) {cmd.body_rate_frd_rad_s[0] = 1e100;}
    EXPECT_FALSE(f.sm.qualify_first_command(cmd, reference(), f.at(10.10)).valid); expect_aborted(f);
  }
}
TEST(RuntimeOwnershipAdditional, FeedbackMetadataZeroFutureEpochAndSequenceAreValidated)
{
  for (int mutation = 0; mutation < 7; ++mutation) {
    Fixture f; f.active(); const auto c = f.at(10.11); auto fb = feedback(false, c);
    if (mutation == 0) {fb.status.timing.sample_time_s = 0;}
    if (mutation == 1) {fb.control.timing.receive_time_s = 11;}
    if (mutation == 2) {fb.status.timing.epoch = 8;}
    if (mutation == 3) {fb.control.timing.receive_sequence = c.event_sequence + 1;}
    if (mutation == 4) {fb.status.timing.valid = false;}
    if (mutation == 5) {fb.control.timing.source.clear();}
    if (mutation == 6) {fb.control.timing.sample_time_s = kRuntimeUnset;}
    EXPECT_FALSE(f.sm.observe_feedback(fb, c)); expect_aborted(f);
  }
}
TEST(RuntimeOwnershipAdditional, NewSessionResetRequiresExplicitNewEpochAndFreshEvidence)
{
  Fixture f; f.active(); auto bad_clock = f.at(9.0); f.sm.evaluate(bad_clock); expect_aborted(f);
  RuntimeClock c{1.0, 8, 1}; auto e = session_evidence(c);
  e.explicit_reset_acknowledged = false; EXPECT_FALSE(f.sm.reset_session(e, c));
  e = session_evidence(c); e.recovery_source.valid = false; EXPECT_FALSE(f.sm.reset_session(e, c));
  c = {10.2, 7, 20}; e = session_evidence(c); EXPECT_FALSE(f.sm.reset_session(e, c));
  c = {1.0, 8, 1}; e = session_evidence(c); ASSERT_TRUE(f.sm.reset_session(e, c));
  EXPECT_EQ(f.sm.state(), State::IDLE); EXPECT_FALSE(f.sm.clock_fault_latched());
  EXPECT_FALSE(f.sm.terminal_output_eligible()); EXPECT_EQ(f.sm.request_generation(), 1u);
  EXPECT_FALSE(f.sm.request_handover({1.1, 8, 2}));
  EXPECT_TRUE(f.sm.start_approach({1.2, 8, 3}));
}
TEST(RuntimeOwnershipAdditional, OldLocalRequestResultCannotAffectRecoveryGeneration)
{
  Fixture f; f.recovery_requested(); ASSERT_EQ(f.sm.request_generation(), 2u);
  EXPECT_FALSE(f.sm.record_request_result({1, ControlModeRequestResult::REJECTED}, f.at(10.13)));
  EXPECT_TRUE(f.sm.recovery_request_pending()); EXPECT_EQ(f.sm.request_result(), ControlModeRequestResult::PENDING);
}
TEST(RuntimeOwnershipAdditional, PreRecoveryFeedbackCannotClearFaultLatch)
{
  Fixture f; f.recovery_requested(); const auto c = f.at(10.13); auto fb = feedback(true, c);
  fb.status.timing.sample_time_s = fb.control.timing.sample_time_s = 10.12;
  EXPECT_FALSE(f.sm.observe_feedback(fb, c)); EXPECT_FALSE(f.sm.recovery_confirmed());
  EXPECT_TRUE(f.sm.recovery_request_pending()); EXPECT_FALSE(f.sm.acknowledge_recovery(f.at(10.14)));
}
TEST(RuntimeOwnershipAdditional, RecoverySourceLossCancelsIndependentRequest)
{
  Fixture f; f.recovery_requested(); const auto c = f.at(10.13);
  EXPECT_FALSE(f.sm.observe_recovery_source({}, c)); expect_aborted(f);
  EXPECT_FALSE(f.sm.recovery_request_pending()); EXPECT_FALSE(f.sm.begin_recovery(f.at(10.14)));
}
TEST(RuntimeOwnershipAdditional, RecoveryTimeoutRequiresNewSessionRatherThanAutomaticRetry)
{
  Fixture f; f.recovery_requested(); f.sm.evaluate(f.at(10.93)); expect_aborted(f);
  EXPECT_FALSE(f.sm.begin_recovery(f.at(10.94)));
  const RuntimeClock c{11.0, 8, 1}; ASSERT_TRUE(f.sm.reset_session(session_evidence(c), c));
  EXPECT_EQ(f.sm.state(), State::IDLE); EXPECT_FALSE(f.sm.terminal_output_eligible());
}
TEST(RuntimeOwnershipAdditional, ConfirmedRecoveryFeedbackLossRelatches)
{
  Fixture f; f.recovery_requested(); auto c = f.at(10.13);
  ASSERT_TRUE(f.sm.observe_feedback(feedback(true, c), c));
  c = f.at(10.14); EXPECT_FALSE(f.sm.observe_feedback(feedback(false, c), c));
  expect_aborted(f); EXPECT_FALSE(f.sm.recovery_confirmed());
  EXPECT_FALSE(f.sm.acknowledge_recovery(f.at(10.15)));
}
TEST(RuntimeOwnershipAdditional, ExitWithInvalidClockIsLocalCloseNotPositionRecovery)
{
  Fixture f; f.active(); f.sm.exit("local close without recovery", {0, 7, 99});
  EXPECT_EQ(f.sm.state(), State::EXIT); EXPECT_EQ(f.sm.intent(), OfflineControlIntent::CLOSED);
  EXPECT_FALSE(f.sm.terminal_output_eligible()); EXPECT_FALSE(f.sm.recovery_confirmed());
  EXPECT_EQ(f.sm.transitions().back().gates.clock, RuntimeGateVerdict::FAIL);
}
TEST(RuntimeOwnershipAdditional, MissingStateHeartbeatRecoveryOrPositionPreventsReady)
{
  Fixture f; ASSERT_TRUE(f.sm.start_approach(f.at(10.0)));
  const auto c = f.at(10.01); EXPECT_FALSE(f.sm.set_terminal_ready(readiness(c), c));
  EXPECT_EQ(f.sm.state(), State::APPROACH_CONTROL); EXPECT_FALSE(f.sm.terminal_output_eligible());
}
TEST(RuntimeOwnershipAdditional, DeadlineIsCheckedBeforeLateFeedback)
{
  Fixture f; f.requested(); const auto c = f.at(10.64);
  EXPECT_FALSE(f.sm.observe_feedback(feedback(false, c), c)); expect_aborted(f);
}
TEST(RuntimeOwnershipAdditional, SameEvaluationTimestampRequiresIncreasingSequence)
{
  Fixture f; f.requested();
  ASSERT_TRUE(f.sm.record_request_result({1, ControlModeRequestResult::ACCEPTED}, f.at(10.03)));
  EXPECT_EQ(f.sm.state(), State::HANDOVER_REQUESTED);
  f.sm.evaluate({10.03, 7, f.sequence}); expect_aborted(f);
}
TEST(RuntimeOwnershipAdditional, ExplicitSourceInvalidationDuringActiveDoesNotWaitForSolver)
{
  Fixture f; f.active(); const auto c = f.at(10.11);
  EXPECT_FALSE(f.sm.observe_recovery_source({}, c)); expect_aborted(f);
}
TEST(RuntimeOwnershipAdditional, RequestResultAndRejectedEventAreAuditable)
{
  Fixture f; f.requested(); EXPECT_FALSE(f.sm.request_handover(f.at(10.04)));
  const auto & e = f.sm.transitions().back(); EXPECT_EQ(e.from, e.to);
  EXPECT_FALSE(e.accepted); EXPECT_EQ(e.request_generation, 1u);
  EXPECT_EQ(e.requested_mode, RequestedControlMode::BODY_RATE); EXPECT_EQ(e.observed_mode, Mode::POSITION);
  EXPECT_EQ(e.request_result, ControlModeRequestResult::PENDING); EXPECT_FALSE(e.reason.empty());
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
