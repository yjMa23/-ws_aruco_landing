#include "runtime_control_ownership_test_fixture.hpp"

namespace aruco_precision_landing_cpp
{
namespace
{
using namespace ownership_test;
using State = RuntimeControlOwnershipState;
// These twelve named behaviors failed on the old implementation before repair.
// before_implementation.tar and reproduction.xml preserve the original API/test run.
TEST(RuntimeOwnershipRegression, ConfirmedWatchdogMustExpireWithoutFirstCommand)
{
  Fixture f; f.confirmed(); f.sm.evaluate(f.at(10.70)); expect_aborted(f);
  EXPECT_EQ(f.sm.last_rejection_reason(), "handover timeout");
}
TEST(RuntimeOwnershipRegression, InvalidActiveFeedbackRevokesImmediately)
{
  Fixture f; f.active(); const auto c = f.at(10.12); auto bad = feedback(false, c);
  bad.status.timing.valid = false;
  EXPECT_FALSE(f.sm.observe_feedback(bad, c)); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, DuplicateRecoveryCannotExtendDeadline)
{
  Fixture f; f.recovery_requested(); const auto gen = f.sm.request_generation();
  EXPECT_FALSE(f.sm.begin_recovery(f.at(10.80))); EXPECT_EQ(f.sm.request_generation(), gen);
  f.sm.evaluate(f.at(10.93)); EXPECT_FALSE(f.sm.recovery_request_pending()); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, ReplayedEvaluationSequenceIsClockFault)
{
  Fixture f; f.active(); f.sm.evaluate({10.11, 7, f.sequence});
  expect_aborted(f); EXPECT_TRUE(f.sm.clock_fault_latched());
}
TEST(RuntimeOwnershipRegression, RequestMustNotEraseObservedPosition)
{
  Fixture f; f.ready(); ASSERT_EQ(f.sm.observed_mode(), ObservedPx4ControlMode::POSITION);
  ASSERT_TRUE(f.sm.request_handover(f.at(10.03)));
  EXPECT_EQ(f.sm.observed_mode(), ObservedPx4ControlMode::POSITION);
}
TEST(RuntimeOwnershipRegression, MissingAttitudeCannotSkipContinuity)
{
  Fixture f; f.confirmed();
  EXPECT_FALSE(f.sm.qualify_first_command(command(), {}, f.at(10.10)).valid); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, NonUnitQuaternionCannotBeSilentlyNormalized)
{
  Fixture f; f.confirmed(); auto bad = reference(); bad.quaternion_wxyz = {2, 0, 0, 0};
  EXPECT_FALSE(f.sm.qualify_first_command(command(), bad, f.at(10.10)).valid); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, ModeLossAfterConfirmationAbortsImmediately)
{
  Fixture f; f.confirmed(); const auto c = f.at(10.09);
  EXPECT_FALSE(f.sm.observe_feedback(feedback(true, c), c)); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, ExpiredPreviousCommandCannotRequestHandover)
{
  auto t = synthetic_limits(); t.max_command_age_s = 0.30; Fixture f(t); f.ready();
  EXPECT_FALSE(f.sm.request_handover(f.at(10.40))); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, ExplicitRejectionRemainsRecorded)
{
  Fixture f; f.requested();
  EXPECT_FALSE(f.sm.record_request_result({f.sm.request_generation(), ControlModeRequestResult::REJECTED}, f.at(10.04)));
  EXPECT_EQ(f.sm.request_result(), ControlModeRequestResult::REJECTED); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, InvalidClockAbortStillLatchesAbortState)
{
  Fixture f; f.active(); f.sm.abort("stop", {0.0, 7, 99}); expect_aborted(f);
  EXPECT_TRUE(f.sm.clock_fault_latched());
}
TEST(RuntimeOwnershipRegression, InvalidAnchorReplacementRevokesOldAnchor)
{
  Fixture f; f.ready(); auto bad = command(10.01, 0); bad.valid = false;
  EXPECT_FALSE(f.sm.freeze_previous_command(bad, reference(10.01), f.at(10.02)));
  EXPECT_FALSE(f.sm.request_handover(f.at(10.03))); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, LateLocalRejectionAfterFeedbackRevokesQualification)
{
  for (bool activate : {false, true}) {
    Fixture f; f.requested(); auto c = f.at(10.06);
    ASSERT_TRUE(f.sm.observe_feedback(feedback(false, c), c));
    if (activate) {ASSERT_TRUE(f.sm.qualify_first_command(command(), reference(), f.at(10.10)).valid);}
    EXPECT_FALSE(f.sm.record_request_result({f.sm.request_generation(), ControlModeRequestResult::REJECTED}, f.at(10.11)));
    expect_aborted(f); EXPECT_EQ(f.sm.request_result(), ControlModeRequestResult::REJECTED);
  }
}
TEST(RuntimeOwnershipRegression, LateRecoveryRejectionCancelsFeedbackConfirmation)
{
  Fixture f; f.recovery_requested(); const auto c = f.at(10.13);
  ASSERT_TRUE(f.sm.observe_feedback(feedback(true, c), c));
  EXPECT_FALSE(f.sm.record_request_result({f.sm.request_generation(), ControlModeRequestResult::REJECTED}, f.at(10.14)));
  EXPECT_FALSE(f.sm.recovery_confirmed());
  EXPECT_FALSE(f.sm.acknowledge_recovery(f.at(10.15))); expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, IllegalRepeatedFirstQualificationRevokesEligibility)
{
  Fixture f; f.active();
  EXPECT_FALSE(f.sm.qualify_first_command(command(10.18), reference(10.18), f.at(10.19)).valid);
  expect_aborted(f);
}
TEST(RuntimeOwnershipRegression, IllegalActiveResetCannotBypassClockOrWatchdog)
{
  Fixture f; f.active(); const RuntimeClock c{1.0, 8, 1};
  EXPECT_FALSE(f.sm.reset_session(session_evidence(c), c));
  expect_aborted(f); EXPECT_TRUE(f.sm.clock_fault_latched());
}
// Added during resumed validation: observations expire even when no terminal
// output is eligible. Each case was executed against the pre-fix implementation.
TEST(RuntimeOwnershipRegression, ApproachTickExpiresObservedMode)
{
  auto t = synthetic_limits(); t.max_feedback_age_s = 0.15;
  Fixture f(t); f.approach();
  f.sm.evaluate(f.at(10.20));
  EXPECT_EQ(f.sm.state(), State::APPROACH_CONTROL);
  EXPECT_EQ(f.sm.observed_mode(), ObservedPx4ControlMode::UNKNOWN);
  EXPECT_FALSE(f.sm.terminal_output_eligible());
}
TEST(RuntimeOwnershipRegression, AbortedTickExpiresObservedMode)
{
  auto t = synthetic_limits(); t.max_feedback_age_s = 0.15;
  Fixture f(t); f.abort_active();
  f.sm.evaluate(f.at(10.30));
  expect_aborted(f);
  EXPECT_EQ(f.sm.observed_mode(), ObservedPx4ControlMode::UNKNOWN);
  EXPECT_EQ(f.sm.latched_failure_reason(), "synthetic solver failure");
}
TEST(RuntimeOwnershipRegression, ClosedTickExpiresObservedMode)
{
  auto t = synthetic_limits(); t.max_feedback_age_s = 0.15;
  Fixture f(t); f.active(); f.sm.exit("synthetic local shutdown", f.at(10.11));
  f.sm.evaluate(f.at(10.30));
  EXPECT_EQ(f.sm.state(), State::EXIT);
  EXPECT_EQ(f.sm.observed_mode(), ObservedPx4ControlMode::UNKNOWN);
  EXPECT_FALSE(f.sm.terminal_output_eligible());
  EXPECT_EQ(f.sm.intent(), OfflineControlIntent::CLOSED);
}
TEST(RuntimeOwnershipRegression, HandoverTimeoutAlsoExpiresObservedMode)
{
  auto t = synthetic_limits(); t.max_feedback_age_s = 0.15;
  Fixture f(t); f.requested(); f.sm.evaluate(f.at(10.70));
  expect_aborted(f);
  EXPECT_EQ(f.sm.last_rejection_reason(), "handover timeout");
  EXPECT_EQ(f.sm.observed_mode(), ObservedPx4ControlMode::UNKNOWN);
}
}  // namespace
}  // namespace aruco_precision_landing_cpp
